/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.sun.management.ThreadMXBean;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.lang.management.ManagementFactory;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class QuaternionTest {
    private static final int ROTATION_COLS = 3;
    private static final int INHOM_COORDS = 3;

    private static final double MIN_RANDOM_VALUE = -100.0;
    private static final double MAX_RANDOM_VALUE = 100.0;

    private static final double MIN_ANGLE_DEGREES = 0.0;
    private static final double MAX_ANGLE_DEGREES = 90.0;

    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final double JACOBIAN_ERROR = 1e-6;

    /**
     * Maximum error of slerp results.
     */
    private static final double SLERP_ERROR = 1e-12;

    /**
     * Angle between two quaternions (as vectors of 4 components) where slerp switches to linear interpolation.
     */
    private static final double SLERP_THRESHOLD_ANGLE = Math.acos(1.0 - 1e-9);

    /**
     * Number of random cases checked by slerp tests.
     */
    private static final int SLERP_TIMES = 100;

    /**
     * Number of steps of the interpolation ratio checked by slerp tests.
     */
    private static final int SLERP_STEPS = 100;

    /**
     * Number of calls used to warm up before measuring allocated memory.
     */
    private static final int WARM_UP_CALLS = 20000;

    /**
     * Number of calls measured when checking allocated memory.
     */
    private static final int MEASURED_CALLS = 100000;

    /**
     * Step of the central differences used to check the left Jacobian.
     */
    private static final double LEFT_JACOBIAN_STEP = 1e-5;

    /**
     * Maximum difference between the left Jacobian and its central difference.
     */
    private static final double LEFT_JACOBIAN_NUMERICAL_ERROR = 1e-8;

    /**
     * Maximum error of the identities satisfied by the left Jacobian.
     */
    private static final double LEFT_JACOBIAN_IDENTITY_ERROR = 1e-14;

    /**
     * Maximum difference of the left Jacobian between both sides of its series threshold.
     */
    private static final double LEFT_JACOBIAN_CONTINUITY_ERROR = 1e-12;

    /**
     * Angle where the left Jacobian switches from its Taylor series to its closed form.
     */
    private static final double LEFT_JACOBIAN_THRESHOLD_ANGLE = 1e-4;

    /**
     * Relative distance to the threshold of the angles checked on both of its sides.
     */
    private static final double LEFT_JACOBIAN_THRESHOLD_OFFSET = 1e-9;

    /**
     * Fixed rotation angles used to check the left Jacobian.
     */
    private static final double[] LEFT_JACOBIAN_ANGLES =
            {0.0, 1e-12, 1e-9, 1e-7, 1e-5, 1e-4, 1e-2, 1.0, Math.PI - 1e-7, Math.PI};

    /**
     * Number of random directions checked by left Jacobian tests.
     */
    private static final int LEFT_JACOBIAN_TIMES = 100;

    /**
     * Value used to check that values outside the result range of an array are not modified.
     */
    private static final double UNTOUCHED = 1234.5;

    /**
     * Length of the arrays used to check slerp on arrays.
     */
    private static final int SLERP_ARRAY_LENGTH = 12;

    /**
     * Position of the 1st quaternion in arrays.
     */
    private static final int OFFSET1 = 1;

    /**
     * Position of the 2nd quaternion in arrays.
     */
    private static final int OFFSET2 = 3;

    /**
     * Position of the result in arrays.
     */
    private static final int RESULT_OFFSET = 5;

    /**
     * Number of quaternions used to check the memory allocated by slerp on arrays.
     */
    private static final int ALLOCATION_KEYFRAMES = 4;

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(4, Quaternion.N_PARAMS);
        assertEquals(3, Quaternion.N_ANGLES);
        assertEquals(1e-7, Quaternion.AXIS_NORM_THRESHOLD, 0.0);
        assertEquals(1e-6, Quaternion.LARGE_AXIS_NORM_THRESHOLD, 0.0);
        assertEquals(1e-8, Quaternion.TRACE_THRESHOLD, 0.0);
    }

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws AlgebraException, RotationException {
        // empty constructor
        var q = new Quaternion();

        // check correctness
        assertEquals(1.0, q.getA(), 0.0);
        assertEquals(0.0, q.getB(), 0.0);
        assertEquals(0.0, q.getC(), 0.0);
        assertEquals(0.0, q.getD(), 0.0);
        assertEquals(Matrix.identity(MatrixRotation3D.INHOM_COORDS, MatrixRotation3D.INHOM_COORDS),
                q.toMatrixRotation().getInternalMatrix());

        // constructor with values
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        q = new Quaternion(a, b, c, d);

        // check correctness
        assertEquals(a, q.getA(), 0.0);
        assertEquals(b, q.getB(), 0.0);
        assertEquals(c, q.getC(), 0.0);
        assertEquals(d, q.getD(), 0.0);

        // constructor from another quaternion
        var q2 = new Quaternion(q);

        // check correctness
        assertEquals(a, q2.getA(), 0.0);
        assertEquals(b, q2.getB(), 0.0);
        assertEquals(c, q2.getC(), 0.0);
        assertEquals(d, q2.getD(), 0.0);

        // constructor from values
        final var values1 = new double[]{a, b, c, d};
        q = new Quaternion(values1);

        // check correctness
        assertEquals(a, q.getA(), 0.0);
        assertEquals(b, q.getB(), 0.0);
        assertEquals(c, q.getC(), 0.0);
        assertEquals(d, q.getD(), 0.0);

        // Force IllegalArgumentException
        final var values2 = new double[]{1, a, b, c, d};
        assertThrows(IllegalArgumentException.class, () ->  new Quaternion(values2));

        // constructor from axis and rotation angle
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var axisRotation = new AxisRotation3D(axis, theta);

        q = new Quaternion(axis, theta);

        // check correctness
        final var axis2 = q.getRotationAxis();
        final var theta2 = q.getRotationAngle();
        assertArrayEquals(axis, axis2, ABSOLUTE_ERROR);
        assertEquals(theta, theta2, ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new Quaternion(new double[]{}, theta));

        // constructor from an axis rotation
        q = new Quaternion(axisRotation);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(q, axisRotation);

        // constructor from roll, pitch and yaw angles
        final var roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        q = new Quaternion(roll, pitch, yaw);
        var matrixRotation = new MatrixRotation3D();
        matrixRotation.setRollPitchYaw(roll, pitch, yaw);

        q2 = matrixRotation.toQuaternion();

        assertEquals(q, q2);

        final var angles = new double[Quaternion.N_ANGLES];
        q.toEulerAngles(angles);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(q, matrixRotation);
        assertEquals(roll, angles[0], ABSOLUTE_ERROR);
        assertEquals(pitch, angles[1], ABSOLUTE_ERROR);
        assertEquals(yaw, angles[2], ABSOLUTE_ERROR);

        // constructor from matrix rotation
        matrixRotation = new MatrixRotation3D(axis, theta);
        q = new Quaternion(matrixRotation);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(q, matrixRotation);
    }

    @Test
    void setA_whenValid_getAReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion();

        // check initial value
        assertEquals(1.0, q.getA(), 0.0);

        // set new values
        q.setA(a);

        // check correctness
        assertEquals(q.getA(), a, 0.0);
    }

    @Test
    void setB_whenValid_getBReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion();

        // check initial value
        assertEquals(0.0, q.getB(), 0.0);

        // set new value
        q.setB(b);

        // check correctness
        assertEquals(q.getB(), b, 0.0);
    }

    @Test
    void setC_whenValid_getCReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion();

        // check initial value
        assertEquals(0.0, q.getC(), 0.0);

        // set new value
        q.setC(c);

        // check correctness
        assertEquals(q.getC(), c, 0.0);
    }

    @Test
    void setD_whenValid_getDReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion();

        // check initial value
        assertEquals(0.0, q.getD(), 0.0);

        // set new value
        q.setD(d);

        // check correctness
        assertEquals(q.getD(), d, 0.0);
    }

    @Test
    void setValues_whenValid_getValuesReturnSameValues() {
        final var randomizer = new UniformRandomizer();
        final var values = new double[Quaternion.N_PARAMS];
        randomizer.fill(values, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion();

        // set values
        q.setValues(values);

        // check correctness
        final var values2 = new double[Quaternion.N_PARAMS];
        final var values3 = q.getValues();
        q.values(values2);

        assertArrayEquals(values, values2, 0.0);
        assertArrayEquals(values, values3, 0.0);

        // Force IllegalArgumentException
        final var invalid = new double[Quaternion.N_PARAMS + 1];
        assertThrows(IllegalArgumentException.class, () -> q.setValues(invalid));
    }

    @Test
    void fromQuaternion_whenValid_copiesValues() {
        final var randomizer = new UniformRandomizer();
        final var values = new double[Quaternion.N_PARAMS];
        randomizer.fill(values, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion(values);

        final var q2 = new Quaternion();
        q2.fromQuaternion(q);

        // check correctness
        assertArrayEquals(values, q.getValues(), 0.0);
        assertArrayEquals(values, q2.getValues(), 0.0);
        assertArrayEquals(q.getValues(), q2.getValues(), 0.0);
        assertEquals(q, q2);
    }

    @Test
    void clone_whenCalled_returnsIndependentCopy() throws CloneNotSupportedException {
        final var randomizer = new UniformRandomizer();
        final var values = new double[Quaternion.N_PARAMS];
        randomizer.fill(values, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion(values);

        final var q2 = q.clone();

        // check correctness
        assertArrayEquals(values, q.getValues(), 0.0);
        assertArrayEquals(values, q2.getValues(), 0.0);
        assertArrayEquals(q.getValues(), q2.getValues(), 0.0);
        assertEquals(q, q2);
    }

    @Test
    void copyTo_whenValid_copiesValuesToDestination() {
        final var randomizer = new UniformRandomizer();
        final var values = new double[Quaternion.N_PARAMS];
        randomizer.fill(values, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion(values);

        final var q2 = new Quaternion();
        q.copyTo(q2);

        // check correctness
        assertArrayEquals(values, q.getValues(), 0.0);
        assertArrayEquals(values, q2.getValues(), 0.0);
        assertArrayEquals(q.getValues(), q2.getValues(), 0.0);
        assertEquals(q, q2);
    }

    @Test
    void setFromAxisAndRotation_whenValid_getAxisAndRotationReturnSameValues() throws AlgebraException, RotationException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var axisRotation = new AxisRotation3D(axis, theta);

        final var q1 = new Quaternion();
        // set values
        q1.setFromAxisAndRotation(axis[0], axis[1], axis[2], theta);

        // check correctness
        assertArrayEquals(axis, q1.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, q1.getRotationAngle(), ABSOLUTE_ERROR);

        // set values with jacobians
        final var jacobianOfTheta1 = new Matrix(Quaternion.N_PARAMS, 1);
        final var jacobianOfAxis1 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_ANGLES);

        q1.setFromAxisAndRotation(axis[0], axis[1], axis[2], theta, jacobianOfTheta1, jacobianOfAxis1);

        // check correctness
        final var halfTheta = theta / 2.0;
        final var c = Math.cos(halfTheta);
        final var s = Math.sin(halfTheta);
        final var halfC = c / 2.0;
        final var halfS = s / 2.0;

        assertEquals(-halfS, jacobianOfTheta1.getElementAtIndex(0), ABSOLUTE_ERROR);
        assertEquals(axis[0] * halfC, jacobianOfTheta1.getElementAtIndex(1), ABSOLUTE_ERROR);
        assertEquals(axis[1] * halfC, jacobianOfTheta1.getElementAtIndex(2), ABSOLUTE_ERROR);
        assertEquals(axis[2] * halfC, jacobianOfTheta1.getElementAtIndex(3), ABSOLUTE_ERROR);

        assertEquals(0.0, jacobianOfAxis1.getElementAt(0, 0), 0.0);
        assertEquals(s, jacobianOfAxis1.getElementAt(1, 0), 0.0);
        assertEquals(0.0, jacobianOfAxis1.getElementAt(2, 0), 0.0);
        assertEquals(0.0, jacobianOfAxis1.getElementAt(3, 0), 0.0);

        assertEquals(0.0, jacobianOfAxis1.getElementAt(0, 1), 0.0);
        assertEquals(0.0, jacobianOfAxis1.getElementAt(1, 1), 0.0);
        assertEquals(s, jacobianOfAxis1.getElementAt(2, 1), 0.0);
        assertEquals(0.0, jacobianOfAxis1.getElementAt(3, 0), 0.0);

        assertEquals(0.0, jacobianOfAxis1.getElementAt(0, 2), 0.0);
        assertEquals(0.0, jacobianOfAxis1.getElementAt(1, 2), 0.0);
        assertEquals(0.0, jacobianOfAxis1.getElementAt(2, 2), 0.0);
        assertEquals(s, jacobianOfAxis1.getElementAt(3, 2), 0.0);

        // Force IllegalArgumentException
        final var invalid = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class,
                () -> q1.setFromAxisAndRotation(axis[0], axis[1], axis[2], theta, invalid, jacobianOfAxis1));
        assertThrows(IllegalArgumentException.class,
                () -> q1.setFromAxisAndRotation(axis[0], axis[1], axis[2], theta, jacobianOfTheta1, invalid));

        // set values
        final var q2 = new Quaternion();
        q2.setFromAxisAndRotation(axis, theta);

        // check correctness
        assertArrayEquals(axis, q2.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, q2.getRotationAngle(), ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> q2.setFromAxisAndRotation(new double[1], theta));

        // set values with jacobians
        final var jacobianOfTheta2 = new Matrix(Quaternion.N_PARAMS, 1);
        final var jacobianOfAxis2 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_ANGLES);

        q2.setFromAxisAndRotation(axis, theta, jacobianOfTheta2, jacobianOfAxis2);

        // check correctness
        assertEquals(-halfS, jacobianOfTheta2.getElementAtIndex(0), ABSOLUTE_ERROR);
        assertEquals(axis[0] * halfC, jacobianOfTheta2.getElementAtIndex(1), ABSOLUTE_ERROR);
        assertEquals(axis[1] * halfC, jacobianOfTheta2.getElementAtIndex(2), ABSOLUTE_ERROR);
        assertEquals(axis[2] * halfC, jacobianOfTheta2.getElementAtIndex(3), ABSOLUTE_ERROR);

        assertEquals(0.0, jacobianOfAxis2.getElementAt(0, 0), 0.0);
        assertEquals(s, jacobianOfAxis2.getElementAt(1, 0), 0.0);
        assertEquals(0.0, jacobianOfAxis2.getElementAt(2, 0), 0.0);
        assertEquals(0.0, jacobianOfAxis2.getElementAt(3, 0), 0.0);

        assertEquals(0.0, jacobianOfAxis2.getElementAt(0, 1), 0.0);
        assertEquals(0.0, jacobianOfAxis2.getElementAt(1, 1), 0.0);
        assertEquals(s, jacobianOfAxis2.getElementAt(2, 1), 0.0);
        assertEquals(0.0, jacobianOfAxis2.getElementAt(3, 0), 0.0);

        assertEquals(0.0, jacobianOfAxis2.getElementAt(0, 2), 0.0);
        assertEquals(0.0, jacobianOfAxis2.getElementAt(1, 2), 0.0);
        assertEquals(0.0, jacobianOfAxis2.getElementAt(2, 2), 0.0);
        assertEquals(s, jacobianOfAxis2.getElementAt(3, 2), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> q2.setFromAxisAndRotation(new double[1], theta, jacobianOfTheta2, jacobianOfAxis2));
        assertThrows(IllegalArgumentException.class,
                () -> q2.setFromAxisAndRotation(axis, theta, invalid, jacobianOfAxis2));
        assertThrows(IllegalArgumentException.class,
                () -> q2.setFromAxisAndRotation(axis, theta, jacobianOfTheta2, invalid));

        // set values
        final var q3 = new Quaternion();
        q3.setFromAxisAndRotation(axisRotation);

        // check correctness
        assertArrayEquals(axis, q3.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, q3.getRotationAngle(), ABSOLUTE_ERROR);

        // set values with jacobians
        final var jacobianOfTheta3 = new Matrix(Quaternion.N_PARAMS, 1);
        final var jacobianOfAxis3 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_ANGLES);

        final var q4 = new Quaternion();
        q4.setFromAxisAndRotation(axisRotation, jacobianOfTheta3, jacobianOfAxis3);

        // check correctness
        assertArrayEquals(axis, q4.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, q4.getRotationAngle(), ABSOLUTE_ERROR);

        assertEquals(-halfS, jacobianOfTheta3.getElementAtIndex(0), ABSOLUTE_ERROR);
        assertEquals(axis[0] * halfC, jacobianOfTheta3.getElementAtIndex(1), ABSOLUTE_ERROR);
        assertEquals(axis[1] * halfC, jacobianOfTheta3.getElementAtIndex(2), ABSOLUTE_ERROR);
        assertEquals(axis[2] * halfC, jacobianOfTheta3.getElementAtIndex(3), ABSOLUTE_ERROR);

        assertEquals(0.0, jacobianOfAxis3.getElementAt(0, 0), 0.0);
        assertEquals(s, jacobianOfAxis3.getElementAt(1, 0), 0.0);
        assertEquals(0.0, jacobianOfAxis3.getElementAt(2, 0), 0.0);
        assertEquals(0.0, jacobianOfAxis3.getElementAt(3, 0), 0.0);

        assertEquals(0.0, jacobianOfAxis3.getElementAt(0, 1), 0.0);
        assertEquals(0.0, jacobianOfAxis3.getElementAt(1, 1), 0.0);
        assertEquals(s, jacobianOfAxis3.getElementAt(2, 1), 0.0);
        assertEquals(0.0, jacobianOfAxis3.getElementAt(3, 0), 0.0);

        assertEquals(0.0, jacobianOfAxis3.getElementAt(0, 2), 0.0);
        assertEquals(0.0, jacobianOfAxis3.getElementAt(1, 2), 0.0);
        assertEquals(0.0, jacobianOfAxis3.getElementAt(2, 2), 0.0);
        assertEquals(s, jacobianOfAxis3.getElementAt(3, 2), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> q4.setFromAxisAndRotation(axisRotation, invalid, jacobianOfAxis3));
        assertThrows(IllegalArgumentException.class,
                () -> q4.setFromAxisAndRotation(axisRotation, jacobianOfTheta3, invalid));
    }

    @Test
    void multiply_whenValid_productMatchesExpected() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var a1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var a2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d1 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d2 = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q1 = new Quaternion(a1, b1, c1, d1);
        final var q2 = new Quaternion(a2, b2, c2, d2);

        final var a = a1 * a2 - b1 * b2 - c1 * c2 - d1 * d2;
        final var b = a1 * b2 + b1 * a2 + c1 * d2 - d1 * c2;
        final var c = a1 * c2 - b1 * d2 + c1 * a2 + d1 * b2;
        final var d = a1 * d2 + b1 * c2 - c1 * b2 + d1 * a2;

        final var q3 = new Quaternion(q1);
        q3.multiply(q2);

        // check correctness
        assertEquals(q3.getA(), a, ABSOLUTE_ERROR);
        assertEquals(q3.getB(), b, ABSOLUTE_ERROR);
        assertEquals(q3.getC(), c, ABSOLUTE_ERROR);
        assertEquals(q3.getD(), d, ABSOLUTE_ERROR);

        final var q4 = q1.multiplyAndReturnNew(q2);

        // check correctness
        assertEquals(q4.getA(), a, ABSOLUTE_ERROR);
        assertEquals(q4.getB(), b, ABSOLUTE_ERROR);
        assertEquals(q4.getC(), c, ABSOLUTE_ERROR);
        assertEquals(q4.getD(), d, ABSOLUTE_ERROR);

        final var q5 = new Quaternion();
        q1.multiply(q2, q5);

        // check correctness
        assertEquals(q5.getA(), a, ABSOLUTE_ERROR);
        assertEquals(q5.getB(), b, ABSOLUTE_ERROR);
        assertEquals(q5.getC(), c, ABSOLUTE_ERROR);
        assertEquals(q5.getD(), d, ABSOLUTE_ERROR);

        final var q6 = new Quaternion();
        Quaternion.product(q1, q2, q6);

        // check correctness
        assertEquals(q6.getA(), a, ABSOLUTE_ERROR);
        assertEquals(q6.getB(), b, ABSOLUTE_ERROR);
        assertEquals(q6.getC(), c, ABSOLUTE_ERROR);
        assertEquals(q6.getD(), d, ABSOLUTE_ERROR);

        final var q7 = new Quaternion();
        final var jacobianQ1 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
        final var jacobianQ2 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
        Quaternion.product(q1, q2, q7, jacobianQ1, jacobianQ2);

        // check correctness
        assertEquals(q7.getA(), a, ABSOLUTE_ERROR);
        assertEquals(q7.getB(), b, ABSOLUTE_ERROR);
        assertEquals(q7.getC(), c, ABSOLUTE_ERROR);
        assertEquals(q7.getD(), d, ABSOLUTE_ERROR);

        assertEquals(a2, jacobianQ1.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(b2, jacobianQ1.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(c2, jacobianQ1.getElementAt(2, 0), ABSOLUTE_ERROR);
        assertEquals(d2, jacobianQ1.getElementAt(3, 0), ABSOLUTE_ERROR);

        assertEquals(-b2, jacobianQ1.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(a2, jacobianQ1.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(-d2, jacobianQ1.getElementAt(2, 1), ABSOLUTE_ERROR);
        assertEquals(c2, jacobianQ1.getElementAt(3, 1), ABSOLUTE_ERROR);

        assertEquals(-c2, jacobianQ1.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(d2, jacobianQ1.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(a2, jacobianQ1.getElementAt(2, 2), ABSOLUTE_ERROR);
        assertEquals(-b2, jacobianQ1.getElementAt(3, 2), ABSOLUTE_ERROR);

        assertEquals(-d2, jacobianQ1.getElementAt(0, 3), ABSOLUTE_ERROR);
        assertEquals(-c2, jacobianQ1.getElementAt(1, 3), ABSOLUTE_ERROR);
        assertEquals(b2, jacobianQ1.getElementAt(2, 3), ABSOLUTE_ERROR);
        assertEquals(a2, jacobianQ1.getElementAt(3, 3), ABSOLUTE_ERROR);

        assertEquals(a1, jacobianQ2.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(b1, jacobianQ2.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(c1, jacobianQ2.getElementAt(2, 0), ABSOLUTE_ERROR);
        assertEquals(d1, jacobianQ2.getElementAt(3, 0), ABSOLUTE_ERROR);

        assertEquals(-b1, jacobianQ2.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(a1, jacobianQ2.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(d1, jacobianQ2.getElementAt(2, 1), ABSOLUTE_ERROR);
        assertEquals(-c1, jacobianQ2.getElementAt(3, 1), ABSOLUTE_ERROR);

        assertEquals(-c1, jacobianQ2.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(-d1, jacobianQ2.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(a1, jacobianQ2.getElementAt(2, 2), ABSOLUTE_ERROR);
        assertEquals(b1, jacobianQ2.getElementAt(3, 2), ABSOLUTE_ERROR);

        assertEquals(-d1, jacobianQ2.getElementAt(0, 3), ABSOLUTE_ERROR);
        assertEquals(c1, jacobianQ2.getElementAt(1, 3), ABSOLUTE_ERROR);
        assertEquals(-b1, jacobianQ2.getElementAt(2, 3), ABSOLUTE_ERROR);
        assertEquals(a1, jacobianQ2.getElementAt(3, 3), ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        final var invalid = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> Quaternion.product(q1, q2, q7, invalid, jacobianQ2));
        assertThrows(IllegalArgumentException.class, () -> Quaternion.product(q1, q2, q7, jacobianQ1, invalid));

        // check correctness of jacobians
        final var q8 = new Quaternion();
        final var jacobianQ3 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
        final var jacobianQ4 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
        Quaternion.product(q1, q2, q8, jacobianQ3, jacobianQ4);

        // check q1 variation
        var diff = new double[4];
        randomizer.fill(diff, -JACOBIAN_ERROR, JACOBIAN_ERROR);
        final var q1b = new Quaternion(q1.getA() + diff[0], q1.getB() + diff[1], q1.getC() + diff[2],
                q1.getD() + diff[3]);
        var qb = new Quaternion();
        Quaternion.product(q1b, q2, qb);

        var diffResult = new double[]{
                qb.getA() - q8.getA(),
                qb.getB() - q8.getB(),
                qb.getC() - q8.getC(),
                qb.getD() - q8.getD()
        };
        var diffResult2 = jacobianQ1.multiplyAndReturnNew(Matrix.newFromArray(diff)).toArray();
        assertArrayEquals(diffResult, diffResult2, ABSOLUTE_ERROR);

        // check q2 variation
        diff = new double[4];
        randomizer.fill(diff, -JACOBIAN_ERROR, JACOBIAN_ERROR);
        final var q2b = new Quaternion(q2.getA() + diff[0], q2.getB() + diff[1], q2.getC() + diff[2],
                q2.getD() + diff[3]);
        qb = new Quaternion();
        Quaternion.product(q1, q2b, qb);

        diffResult = new double[]{
                qb.getA() - q8.getA(),
                qb.getB() - q8.getB(),
                qb.getC() - q8.getC(),
                qb.getD() - q8.getD()
        };
        diffResult2 = jacobianQ2.multiplyAndReturnNew(Matrix.newFromArray(diff)).toArray();
        assertArrayEquals(diffResult, diffResult2, ABSOLUTE_ERROR);
    }

    @Test
    void setFromEulerAngles_whenValid_setsExpectedQuaternion() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var jacobian1 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_ANGLES);

        final var q1 = new Quaternion();
        q1.setFromEulerAngles(roll, pitch, yaw, jacobian1);

        // check correctness
        var angles = q1.toEulerAngles();
        assertEquals(roll, angles[0], ABSOLUTE_ERROR);
        assertEquals(pitch, angles[1], ABSOLUTE_ERROR);
        assertEquals(yaw, angles[2], ABSOLUTE_ERROR);

        final var halfRoll = roll / 2.0;
        final var halfPitch = pitch / 2.0;
        final var halfYaw = yaw / 2.0;

        final var sr = Math.sin(halfRoll);
        final var sp = Math.sin(halfPitch);
        final var sy = Math.sin(halfYaw);

        final var cr = Math.cos(halfRoll);
        final var cp = Math.cos(halfPitch);
        final var cy = Math.cos(halfYaw);

        final var tmp1 = -cy * cp * sr + sy * sp * cr;
        final var tmp2 = 0.5 * (cy * cp * cr + sy * sp * sr);
        final var tmp3 = -cy * sp * sr + sy * cp * cr;
        final var tmp4 = -sy * cp * sr - cy * sp * cr;
        final var tmp5 = -cy * sp * cr + sy * cp * sr;
        final var tmp6 = -cy * sp * sr - sy * cp * cr;
        final var tmp7 = 0.5 * (cy * cp * cr - sy * sp * sr);
        final var tmp8 = -cy * cp * sr - sy * sp * cr;
        final var tmp9 = -sy * cp * cr + cy * sp * sr;
        final var tmp10 = -sy * sp * cr + cy * cp * sr;
        assertEquals(0.5 * tmp1, jacobian1.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(tmp2, jacobian1.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp3, jacobian1.getElementAt(2, 0), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp4, jacobian1.getElementAt(3, 0), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp5, jacobian1.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp6, jacobian1.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(tmp7, jacobian1.getElementAt(2, 1), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp8, jacobian1.getElementAt(3, 1), ABSOLUTE_ERROR);

        assertEquals(0.5 * tmp9, jacobian1.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp4, jacobian1.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp10, jacobian1.getElementAt(2, 2), ABSOLUTE_ERROR);
        assertEquals(tmp2, jacobian1.getElementAt(3, 2), ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        final var invalid = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> q1.setFromEulerAngles(roll, pitch, yaw, invalid));

        // set values
        final var q2 = new Quaternion();
        q2.setFromEulerAngles(roll, pitch, yaw);

        // check correctness
        angles = q2.toEulerAngles();
        assertEquals(roll, angles[0], ABSOLUTE_ERROR);
        assertEquals(pitch, angles[1], ABSOLUTE_ERROR);
        assertEquals(yaw, angles[2], ABSOLUTE_ERROR);

        // set values and jacobian
        final var jacobian2 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_ANGLES);
        final var q3 = new Quaternion();
        q3.setFromEulerAngles(new double[]{roll, pitch, yaw}, jacobian2);

        // check correctness
        angles = q3.toEulerAngles();
        assertEquals(roll, angles[0], ABSOLUTE_ERROR);
        assertEquals(pitch, angles[1], ABSOLUTE_ERROR);
        assertEquals(yaw, angles[2], ABSOLUTE_ERROR);

        assertEquals(0.5 * tmp1, jacobian2.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(tmp2, jacobian2.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp3, jacobian2.getElementAt(2, 0), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp4, jacobian2.getElementAt(3, 0), ABSOLUTE_ERROR);

        assertEquals(0.5 * tmp5, jacobian2.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp6, jacobian2.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(tmp7, jacobian2.getElementAt(2, 1), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp8, jacobian2.getElementAt(3, 1), ABSOLUTE_ERROR);

        assertEquals(0.5 * tmp9, jacobian2.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp4, jacobian2.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(0.5 * tmp10, jacobian2.getElementAt(2, 2), ABSOLUTE_ERROR);
        assertEquals(tmp2, jacobian2.getElementAt(3, 2), ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> q3.setFromEulerAngles(new double[1], jacobian2));
        assertThrows(IllegalArgumentException.class,
                () -> q3.setFromEulerAngles(new double[]{roll, pitch, yaw}, invalid));

        // set values
        final var q4 = new Quaternion();
        q4.setFromEulerAngles(new double[]{roll, pitch, yaw});

        // check correctness
        angles = q4.toEulerAngles();
        assertEquals(roll, angles[0], ABSOLUTE_ERROR);
        assertEquals(pitch, angles[1], ABSOLUTE_ERROR);
        assertEquals(yaw, angles[2], ABSOLUTE_ERROR);
    }

    @Test
    void toMatrixRotation_whenFromEulerAngles_returnsExpectedRotation() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var rot = new MatrixRotation3D();
        rot.setRollPitchYaw(roll, pitch, yaw);

        final var rot2 = new MatrixRotation3D();
        final var jacobian1 = new Matrix(9, 3);
        Quaternion.eulerToMatrixRotation(roll, pitch, yaw, rot2, jacobian1);

        // check correctness
        assertEquals(rot, rot2);

        final var sr = Math.sin(roll);
        final var cr = Math.cos(roll);
        final var sp = Math.sin(pitch);
        final var cp = Math.cos(pitch);
        final var sy = Math.sin(yaw);
        final var cy = Math.cos(yaw);

        final var tmp1 = -cr * sy + sr * sp * cy;
        final var tmp2 = cr * cy + sr * sp * sy;
        final var tmp3 = sr * sy + cr * sp * cy;
        final var tmp4 = -sr * cy + cr * sp * sy;
        final var tmp5 = cr * sy - sr * sp * cy;
        final var tmp6 = -cr * cy - sr * sp * sy;
        final var tmp7 = sr * cy - cr * sp * sy;

        assertEquals(cp * cy, rot2.internalMatrix.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(cp * sy, rot2.internalMatrix.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(-sp, rot2.internalMatrix.getElementAt(2, 0), ABSOLUTE_ERROR);

        assertEquals(tmp1, rot2.internalMatrix.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(tmp2, rot2.internalMatrix.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(sr * cp, rot2.internalMatrix.getElementAt(2, 1), ABSOLUTE_ERROR);

        assertEquals(tmp3, rot2.internalMatrix.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(tmp4, rot2.internalMatrix.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(cr * cp, rot2.internalMatrix.getElementAt(2, 2), ABSOLUTE_ERROR);

        assertEquals(0.0, jacobian1.getElementAt(0, 0), 0.0);
        assertEquals(0.0, jacobian1.getElementAt(1, 0), 0.0);
        assertEquals(0.0, jacobian1.getElementAt(2, 0), 0.0);
        assertEquals(tmp3, jacobian1.getElementAt(3, 0), ABSOLUTE_ERROR);
        assertEquals(tmp4, jacobian1.getElementAt(4, 0), ABSOLUTE_ERROR);
        assertEquals(cr * cp, jacobian1.getElementAt(5, 0), ABSOLUTE_ERROR);
        assertEquals(tmp5, jacobian1.getElementAt(6, 0), ABSOLUTE_ERROR);
        assertEquals(tmp6, jacobian1.getElementAt(7, 0), ABSOLUTE_ERROR);
        assertEquals(-sr * cp, jacobian1.getElementAt(8, 0), ABSOLUTE_ERROR);

        assertEquals(-sp * cy, jacobian1.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(-sp * sy, jacobian1.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(-cp, jacobian1.getElementAt(2, 1), ABSOLUTE_ERROR);
        assertEquals(sr * cp * cy, jacobian1.getElementAt(3, 1), ABSOLUTE_ERROR);
        assertEquals(sr * cp * sy, jacobian1.getElementAt(4, 1), ABSOLUTE_ERROR);
        assertEquals(-sr * sp, jacobian1.getElementAt(5, 1), ABSOLUTE_ERROR);
        assertEquals(cr * cp * cy, jacobian1.getElementAt(6, 1), ABSOLUTE_ERROR);
        assertEquals(cr * cp * sy, jacobian1.getElementAt(7, 1), ABSOLUTE_ERROR);
        assertEquals(-cr * sp, jacobian1.getElementAt(8, 1), ABSOLUTE_ERROR);

        assertEquals(-cp * sy, jacobian1.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(cp * cy, jacobian1.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(0.0, jacobian1.getElementAt(2, 2), 0.0);
        assertEquals(tmp6, jacobian1.getElementAt(3, 2), ABSOLUTE_ERROR);
        assertEquals(tmp1, jacobian1.getElementAt(4, 2), ABSOLUTE_ERROR);
        assertEquals(0.0, jacobian1.getElementAt(5, 2), 0.0);
        assertEquals(tmp7, jacobian1.getElementAt(6, 2), ABSOLUTE_ERROR);
        assertEquals(tmp3, jacobian1.getElementAt(7, 2), ABSOLUTE_ERROR);
        assertEquals(0.0, jacobian1.getElementAt(8, 2), 0.0);

        // Force IllegalArgumentException
        final var invalid = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.eulerToMatrixRotation(roll, pitch, yaw, rot2, invalid));

        // set new values
        final var rot3 = new MatrixRotation3D();
        Quaternion.eulerToMatrixRotation(roll, pitch, yaw, rot3);

        // check correctness
        assertEquals(rot, rot3);

        // set new values
        final var rot4 = new MatrixRotation3D();
        final var jacobian2 = new Matrix(9, 3);
        Quaternion.eulerToMatrixRotation(new double[]{roll, pitch, yaw}, rot4, jacobian2);

        // check correctness
        assertEquals(rot, rot4);

        assertEquals(cp * cy, rot4.internalMatrix.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(cp * sy, rot4.internalMatrix.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(-sp, rot4.internalMatrix.getElementAt(2, 0), ABSOLUTE_ERROR);

        assertEquals(tmp1, rot4.internalMatrix.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(tmp2, rot4.internalMatrix.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(sr * cp, rot4.internalMatrix.getElementAt(2, 1), ABSOLUTE_ERROR);

        assertEquals(tmp3, rot4.internalMatrix.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(tmp4, rot4.internalMatrix.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(cr * cp, rot4.internalMatrix.getElementAt(2, 2), ABSOLUTE_ERROR);

        assertEquals(0.0, jacobian2.getElementAt(0, 0), 0.0);
        assertEquals(0.0, jacobian2.getElementAt(1, 0), 0.0);
        assertEquals(0.0, jacobian2.getElementAt(2, 0), 0.0);
        assertEquals(tmp3, jacobian2.getElementAt(3, 0), ABSOLUTE_ERROR);
        assertEquals(tmp4, jacobian2.getElementAt(4, 0), ABSOLUTE_ERROR);
        assertEquals(cr * cp, jacobian2.getElementAt(5, 0),  ABSOLUTE_ERROR);
        assertEquals(tmp5, jacobian2.getElementAt(6, 0), ABSOLUTE_ERROR);
        assertEquals(tmp6, jacobian2.getElementAt(7, 0), ABSOLUTE_ERROR);
        assertEquals(-sr * cp, jacobian2.getElementAt(8, 0), ABSOLUTE_ERROR);

        assertEquals(-sp * cy, jacobian2.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(-sp * sy, jacobian2.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(-cp, jacobian2.getElementAt(2, 1), ABSOLUTE_ERROR);
        assertEquals(sr * cp * cy, jacobian2.getElementAt(3, 1), ABSOLUTE_ERROR);
        assertEquals(sr * cp * sy, jacobian2.getElementAt(4, 1), ABSOLUTE_ERROR);
        assertEquals(-sr * sp, jacobian2.getElementAt(5, 1), ABSOLUTE_ERROR);
        assertEquals(cr * cp * cy, jacobian2.getElementAt(6, 1), ABSOLUTE_ERROR);
        assertEquals(cr * cp * sy, jacobian2.getElementAt(7, 1), ABSOLUTE_ERROR);
        assertEquals(-cr * sp, jacobian2.getElementAt(8, 1), ABSOLUTE_ERROR);

        assertEquals(-cp * sy, jacobian2.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(cp * cy, jacobian2.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(0.0, jacobian2.getElementAt(2, 2), 0.0);
        assertEquals(tmp6, jacobian2.getElementAt(3, 2), ABSOLUTE_ERROR);
        assertEquals(tmp1, jacobian2.getElementAt(4, 2), ABSOLUTE_ERROR);
        assertEquals(0.0, jacobian2.getElementAt(5, 2), 0.0);
        assertEquals(tmp7, jacobian2.getElementAt(6, 2), ABSOLUTE_ERROR);
        assertEquals(tmp3, jacobian2.getElementAt(7, 2), ABSOLUTE_ERROR);
        assertEquals(0.0, jacobian2.getElementAt(8, 2), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.eulerToMatrixRotation(new double[1], rot2, jacobian2));
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.eulerToMatrixRotation(new double[]{roll, pitch, yaw}, rot2, invalid));

        // set new values
        final var rot5 = new MatrixRotation3D();
        Quaternion.eulerToMatrixRotation(new double[]{roll, pitch, yaw}, rot5);

        // check correctness
        assertEquals(rot, rot5);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> Quaternion.eulerToMatrixRotation(new double[1], rot2));
    }

    @Test
    void toAxisAndRotationAngle_whenValid_returnsExpectedValues() throws AlgebraException, RotationException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q = new Quaternion(axis, theta);

        final var axis2 = new double[Quaternion.N_ANGLES];
        final var jacobianAngle = new Matrix(1, Quaternion.N_PARAMS);
        final var jacobianAxis = new Matrix(Quaternion.N_ANGLES, Quaternion.N_PARAMS);
        var theta2 = q.toAxisAndRotationAngle(axis2, jacobianAngle, jacobianAxis);

        // check correctness
        assertArrayEquals(axis, axis2, ABSOLUTE_ERROR);
        assertEquals(theta, theta2, ABSOLUTE_ERROR);

        final var n = Math.sqrt(q.getB() * q.getB() + q.getC() * q.getC() + q.getD() * q.getD());
        final var s = q.getA();
        final var denom = n * n + s * s;
        final var aN = 2.0 * s / denom;
        final var aS = -2.0 * n / denom;

        assertEquals(jacobianAngle.getElementAtIndex(0), aS, ABSOLUTE_ERROR);
        assertEquals(jacobianAngle.getElementAtIndex(1), axis[0] * aN, ABSOLUTE_ERROR);
        assertEquals(jacobianAngle.getElementAtIndex(2), axis[1] * aN, ABSOLUTE_ERROR);
        assertEquals(jacobianAngle.getElementAtIndex(3), axis[2] * aN, ABSOLUTE_ERROR);

        final var uV = Matrix.identity(3, 3);
        uV.multiplyByScalar(n);
        uV.subtract(Matrix.newFromArray(new double[]{q.getB(), q.getC(), q.getD()}, true)
                .multiplyAndReturnNew(Matrix.newFromArray(axis2, false)));
        uV.multiplyByScalar(1.0 / (n * n));

        assertEquals(jacobianAxis.getSubmatrix(0, 1, 2, 3), uV);
        assertArrayEquals(new double[]{0.0, 0.0, 0.0},
                jacobianAxis.getSubmatrix(0, 0, 2, 0).toArray(),
                0.0);

        theta2 = q.toAxisAndRotationAngle(axis2);

        // check correctness
        assertArrayEquals(axis, axis2, ABSOLUTE_ERROR);
        assertEquals(theta, theta2, ABSOLUTE_ERROR);

        var axisRotation = new AxisRotation3D();
        q.toAxisRotation(axisRotation);

        // check correctness
        assertArrayEquals(axis, axisRotation.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, axisRotation.getRotationAngle(), ABSOLUTE_ERROR);

        axisRotation = q.toAxisRotation();

        // check correctness
        assertArrayEquals(axis, axisRotation.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, axisRotation.getRotationAngle(), ABSOLUTE_ERROR);
    }

    @Test
    void toRotationVector_whenValid_returnsExpectedVector() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q = new Quaternion(axis, theta);

        final var rotationVector1 = new double[axis.length];
        final var jacobian = new Matrix(Quaternion.N_ANGLES, Quaternion.N_PARAMS);

        q.toRotationVector(rotationVector1, jacobian);

        // check correctness
        final var axis2 = new double[axis.length];
        final var jacobianAngle = new Matrix(1, Quaternion.N_PARAMS);
        final var jacobianAxis = new Matrix(Quaternion.N_ANGLES, Quaternion.N_PARAMS);
        final var theta2 = q.toAxisAndRotationAngle(axis2, jacobianAngle, jacobianAxis);
        final var vA = Matrix.newFromArray(axis2, true);
        final var vQ = vA.multiplyAndReturnNew(jacobianAngle).addAndReturnNew(
                jacobianAxis.multiplyByScalarAndReturnNew(theta2));

        // rotation vector is proportional to rotation axis but having a norm equal
        // to the rotation angle
        assertEquals(ArrayUtils.dotProduct(rotationVector1, axis), Math.abs(theta), ABSOLUTE_ERROR);

        assertTrue(jacobian.equals(vQ, ABSOLUTE_ERROR));

        // throw IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> q.toRotationVector(new double[1], jacobian));
        final var m = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> q.toRotationVector(rotationVector1, m));

        final var rotationVector2 = new double[axis.length];
        q.toRotationVector(rotationVector2);

        // rotation vector is proportional to rotation axis but having a norm equal
        // to the rotation angle
        assertEquals(ArrayUtils.dotProduct(rotationVector2, axis), Math.abs(theta), ABSOLUTE_ERROR);
    }

    @Test
    void toEulerAngles_whenValid_returnsExpectedAngles() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var rot = new MatrixRotation3D();
        rot.setRollPitchYaw(roll, pitch, yaw);

        final var q = new Quaternion(roll, pitch, yaw);

        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(rot, q);

        var angles = new double[Quaternion.N_ANGLES];
        final var jacobian = new Matrix(Quaternion.N_ANGLES, Quaternion.N_PARAMS);

        q.toEulerAngles(angles, jacobian);

        // check correctness
        assertEquals(roll, angles[0], ABSOLUTE_ERROR);
        assertEquals(pitch, angles[1], ABSOLUTE_ERROR);
        assertEquals(yaw, angles[2], ABSOLUTE_ERROR);

        final var a = q.getA();
        final var b = q.getB();
        final var c = q.getC();
        final var d = q.getD();

        final var y1 = 2.0 * c * d + 2.0 * a * b;
        final var x1 = a * a - b * b - c * c + d * d;
        final var z2 = -2.0 * b * d + 2.0 * a * c;
        final var y3 = 2.0 * b * c + 2.0 * a * d;
        final var x3 = a * a + b * b - c * c - d * d;

        final var dx1dq = new double[]{2 * a, -2 * b, -2 * c, 2 * d};
        final var dy1dq = new double[]{2 * b, 2 * a, 2 * d, 2 * c};
        final var dz2dq = new double[]{2 * c, -2 * d, 2 * a, -2 * b};
        final var dx3dq = new double[]{2 * a, 2 * b, -2 * c, -2 * d};
        final var dy3dq = new double[]{2 * d, 2 * c, 2 * b, 2 * a};

        final var de1dx1 = -y1 / (x1 * x1 + y1 * y1);
        final var de1dy1 = x1 / (x1 * x1 + y1 * y1);
        final var de2dz2 = 1 / Math.sqrt(1 - z2 * z2);
        final var de3dx3 = -y3 / (x3 * x3 + y3 * y3);
        final var de3dy3 = x3 / (x3 * x3 + y3 * y3);

        // de1dq = de1dx1 * dx1dq + de1dy * dy1dq
        ArrayUtils.multiplyByScalar(dx1dq, de1dx1, dx1dq);
        ArrayUtils.multiplyByScalar(dy1dq, de1dy1, dy1dq);
        final var de1dq = ArrayUtils.sumAndReturnNew(dx1dq, dy1dq);

        // de2dq = de2dz2 * dz2dq
        final var de2dq = ArrayUtils.multiplyByScalarAndReturnNew(dz2dq, de2dz2);

        // de3dq = de3dx3 * dx3dq + de3dy3 * dy3dq
        ArrayUtils.multiplyByScalar(dx3dq, de3dx3, dx3dq);
        ArrayUtils.multiplyByScalar(dy3dq, de3dy3, dy3dq);
        final var de3dq = ArrayUtils.sumAndReturnNew(dx3dq, dy3dq);

        assertEquals(de1dq[0], jacobian.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(de1dq[1], jacobian.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(de1dq[2], jacobian.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(de1dq[3], jacobian.getElementAt(0, 3), ABSOLUTE_ERROR);

        assertEquals(de2dq[0], jacobian.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(de2dq[1], jacobian.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(de2dq[2], jacobian.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(de2dq[3], jacobian.getElementAt(1, 3), ABSOLUTE_ERROR);

        assertEquals(de3dq[0], jacobian.getElementAt(2, 0), ABSOLUTE_ERROR);
        assertEquals(de3dq[1], jacobian.getElementAt(2, 1), ABSOLUTE_ERROR);
        assertEquals(de3dq[2], jacobian.getElementAt(2, 2), ABSOLUTE_ERROR);
        assertEquals(de3dq[3], jacobian.getElementAt(2, 3), ABSOLUTE_ERROR);

        angles = new double[Quaternion.N_ANGLES];
        q.toEulerAngles(angles);

        // check correctness
        assertEquals(roll, angles[0], ABSOLUTE_ERROR);
        assertEquals(pitch, angles[1], ABSOLUTE_ERROR);
        assertEquals(yaw, angles[2], ABSOLUTE_ERROR);
    }

    @Test
    void quaternionMatrix_whenValid_returnsExpectedMatrix() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var roll1 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw1 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var roll2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var q1 = new Quaternion(roll1, pitch1, yaw1);
        final var q2 = new Quaternion(roll2, pitch2, yaw2);

        final var q = q1.multiplyAndReturnNew(q2);

        // check that quaternion product can be expressed as the matrix
        // product m1 with quaternion q2 expressed as a column vector
        var m1 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
        q1.quaternionMatrix(m1);

        final var m2 = Matrix.newFromArray(q2.getValues(), true);
        var m = m1.multiplyAndReturnNew(m2);

        assertArrayEquals(q.getValues(), m.getBuffer(), ABSOLUTE_ERROR);

        m1 = q1.toQuaternionMatrix();
        m = m1.multiplyAndReturnNew(m2);
        assertArrayEquals(q.getValues(), m.getBuffer(), ABSOLUTE_ERROR);
    }

    @Test
    void conjugate_whenValid_returnsConjugateQuaternion() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q = new Quaternion(a, b, c, d);

        // check correctness
        assertEquals(a, q.getA(), 0.0);
        assertEquals(b, q.getB(), 0.0);
        assertEquals(c, q.getC(), 0.0);
        assertEquals(d, q.getD(), 0.0);

        // conjugate
        final var qc1 = new Quaternion();
        final var jacobian = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
        q.conjugate(qc1, jacobian);

        // check correctness
        assertEquals(qc1.getA(), q.getA(), 0.0);
        assertEquals(-qc1.getB(), q.getB(), 0.0);
        assertEquals(-qc1.getC(), q.getC(), 0.0);
        assertEquals(-qc1.getD(), q.getD(), 0.0);

        assertEquals(1.0, jacobian.getElementAt(0, 0), 0.0);
        assertEquals(0.0, jacobian.getElementAt(1, 0), 0.0);
        assertEquals(0.0, jacobian.getElementAt(2, 0), 0.0);
        assertEquals(0.0, jacobian.getElementAt(3, 0), 0.0);

        assertEquals(0.0, jacobian.getElementAt(0, 1), 0.0);
        assertEquals(-1.0, jacobian.getElementAt(1, 1), 0.0);
        assertEquals(0.0, jacobian.getElementAt(2, 1), 0.0);
        assertEquals(0.0, jacobian.getElementAt(3, 0), 0.0);

        assertEquals(0.0, jacobian.getElementAt(0, 2), 0.0);
        assertEquals(0.0, jacobian.getElementAt(1, 2), 0.0);
        assertEquals(-1.0, jacobian.getElementAt(2, 2), 0.0);
        assertEquals(0.0, jacobian.getElementAt(3, 2), 0.0);

        assertEquals(0.0, jacobian.getElementAt(0, 3), 0.0);
        assertEquals(0.0, jacobian.getElementAt(1, 3), 0.0);
        assertEquals(0.0, jacobian.getElementAt(2, 3), 0.0);
        assertEquals(-1.0, jacobian.getElementAt(3, 3), 0.0);

        final var qc2 = new Quaternion();
        q.conjugate(qc2);

        final var qcB = q.conjugateAndReturnNew();

        // check correctness
        assertEquals(q.getA(), qc2.getA(), 0.0);
        assertEquals(-q.getB(), qc2.getB(), 0.0);
        assertEquals(-q.getC(), qc2.getC(), 0.0);
        assertEquals(-q.getD(), qc2.getD(), 0.0);

        assertEquals(qc2, qcB);

        // conjugate of conjugate is the same as the original quaternion
        qc2.conjugate(qc2);
        assertEquals(qc2, q);
        final var m = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> q.conjugate(qc2, m));
    }

    @Test
    void quaternionMatrixN_whenValid_returnsExpectedMatrix() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var roll1 = randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES) * Math.PI / 180.0;
        final var pitch1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw1 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var roll2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var q1 = new Quaternion(roll1, pitch1, yaw1);
        final var q2 = new Quaternion(roll2, pitch2, yaw2);

        final var q = q1.multiplyAndReturnNew(q2);

        // check that quaternion product can be expressed as the matrix
        // product m1 with quaternion q2 expressed as a column vector
        var m2 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
        q2.quaternionMatrixN(m2);

        final var m1 = Matrix.newFromArray(q1.getValues(), true);
        var m = m2.multiplyAndReturnNew(m1);

        assertArrayEquals(q.getValues(), m.getBuffer(), ABSOLUTE_ERROR);

        m2 = q2.toQuaternionMatrixN();
        m = m2.multiplyAndReturnNew(m1);
        assertArrayEquals(q.getValues(), m.getBuffer(), ABSOLUTE_ERROR);
    }

    @Test
    void toMatrixRotation_whenValid_returnsEquivalentMatrixRotation() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var matrixRot = new MatrixRotation3D();
        matrixRot.setRollPitchYaw(roll, pitch, yaw);

        final var q = new Quaternion(roll, pitch, yaw);

        final var m1 = new Matrix(MatrixRotation3D.ROTATION3D_INHOM_MATRIX_ROWS,
                MatrixRotation3D.ROTATION3D_INHOM_MATRIX_COLS);
        final var jacobian = new Matrix(9, 4);
        q.toMatrixRotation(m1, jacobian);

        assertTrue(m1.equals(matrixRot.internalMatrix, ABSOLUTE_ERROR));

        final var a = q.getA();
        final var b = q.getB();
        final var c = q.getC();
        final var d = q.getD();

        assertEquals(2 * a, jacobian.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(2 * d, jacobian.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(-2 * c, jacobian.getElementAt(2, 0), ABSOLUTE_ERROR);
        assertEquals(-2 * d, jacobian.getElementAt(3, 0), ABSOLUTE_ERROR);
        assertEquals(2 * a, jacobian.getElementAt(4, 0), ABSOLUTE_ERROR);
        assertEquals(2 * b, jacobian.getElementAt(5, 0), ABSOLUTE_ERROR);
        assertEquals(2 * c, jacobian.getElementAt(6, 0), ABSOLUTE_ERROR);
        assertEquals(-2 * b, jacobian.getElementAt(7, 0), ABSOLUTE_ERROR);
        assertEquals(2 * a, jacobian.getElementAt(8, 0), ABSOLUTE_ERROR);

        assertEquals(2 * b, jacobian.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(2 * c, jacobian.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(2 * d, jacobian.getElementAt(2, 1), ABSOLUTE_ERROR);
        assertEquals(2 * c, jacobian.getElementAt(3, 1), ABSOLUTE_ERROR);
        assertEquals(-2 * b, jacobian.getElementAt(4, 1), ABSOLUTE_ERROR);
        assertEquals(2 * a, jacobian.getElementAt(5, 1), ABSOLUTE_ERROR);
        assertEquals(2 * d, jacobian.getElementAt(6, 1), ABSOLUTE_ERROR);
        assertEquals(-2 * a, jacobian.getElementAt(7, 1), ABSOLUTE_ERROR);
        assertEquals(-2 * b, jacobian.getElementAt(8, 1), ABSOLUTE_ERROR);

        assertEquals(-2 * c, jacobian.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(2 * b, jacobian.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(-2 * a, jacobian.getElementAt(2, 2), ABSOLUTE_ERROR);
        assertEquals(2 * b, jacobian.getElementAt(3, 2), ABSOLUTE_ERROR);
        assertEquals(2 * c, jacobian.getElementAt(4, 2), ABSOLUTE_ERROR);
        assertEquals(2 * d, jacobian.getElementAt(5, 2), ABSOLUTE_ERROR);
        assertEquals(2 * a, jacobian.getElementAt(6, 2), ABSOLUTE_ERROR);
        assertEquals(2 * d, jacobian.getElementAt(7, 2), ABSOLUTE_ERROR);
        assertEquals(-2 * c, jacobian.getElementAt(8, 2), ABSOLUTE_ERROR);

        assertEquals(-2 * d, jacobian.getElementAt(0, 3), ABSOLUTE_ERROR);
        assertEquals(2 * a, jacobian.getElementAt(1, 3), ABSOLUTE_ERROR);
        assertEquals(2 * b, jacobian.getElementAt(2, 3), ABSOLUTE_ERROR);
        assertEquals(-2 * a, jacobian.getElementAt(3, 3), ABSOLUTE_ERROR);
        assertEquals(-2 * d, jacobian.getElementAt(4, 3), ABSOLUTE_ERROR);
        assertEquals(2 * c, jacobian.getElementAt(5, 3), ABSOLUTE_ERROR);
        assertEquals(2 * b, jacobian.getElementAt(6, 3), ABSOLUTE_ERROR);
        assertEquals(2 * c, jacobian.getElementAt(7, 3), ABSOLUTE_ERROR);
        assertEquals(2 * d, jacobian.getElementAt(8, 3), ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        final var m = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> q.toMatrixRotation(m1, m));
        assertThrows(IllegalArgumentException.class, () -> q.toMatrixRotation(m, jacobian));

        final var m2 = new Matrix(MatrixRotation3D.ROTATION3D_INHOM_MATRIX_ROWS,
                MatrixRotation3D.ROTATION3D_INHOM_MATRIX_COLS);
        q.toMatrixRotation(m2);

        assertTrue(m2.equals(matrixRot.internalMatrix, ABSOLUTE_ERROR));

        // Force IllegalArgumentException
        final var m3 = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> q.toMatrixRotation(m3));

        final var matrixRot2 = new MatrixRotation3D();
        q.toMatrixRotation(matrixRot2);

        assertEquals(matrixRot, matrixRot2);

        final var matrixRot3 = q.toMatrixRotation();

        assertEquals(matrixRot, matrixRot3);
    }

    @Test
    void rotate_whenValid_returnsRotatedPoint() throws ColinearPointsException, AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var matrixRot = new MatrixRotation3D();
        matrixRot.setRollPitchYaw(roll, pitch, yaw);

        final var q = new Quaternion(roll, pitch, yaw);

        // create 3 random points
        final var point1 = new HomogeneousPoint3D();
        point1.setInhomogeneousCoordinates(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var point2 = new HomogeneousPoint3D();
        point2.setInhomogeneousCoordinates(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var point3 = new HomogeneousPoint3D();
        point3.setInhomogeneousCoordinates(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        // ensure that points are not co-linear

        while (Plane.areColinearPoints(point1, point2, point3)) {
            point2.setInhomogeneousCoordinates(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            point3.setInhomogeneousCoordinates(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        }

        // create plane passing through all three points
        final var plane = new Plane(point1, point2, point3);
        assertTrue(plane.isLocus(point1, ABSOLUTE_ERROR));
        assertTrue(plane.isLocus(point2, ABSOLUTE_ERROR));
        assertTrue(plane.isLocus(point3, ABSOLUTE_ERROR));

        // now rotate points
        final var jacobianPoint1A = new Matrix(3, 3);
        final var jacobianQuaternion1A = new Matrix(3, 4);
        final var rotPoint1A = Point3D.create();
        Quaternion.rotate(q, point1, rotPoint1A, jacobianPoint1A, jacobianQuaternion1A);

        final var rotPoint1B = Point3D.create();
        final var jacobianPoint1B = new Matrix(3, 3);
        final var jacobianQuaternion1B = new Matrix(3, 4);
        q.rotate(point1, rotPoint1B, jacobianPoint1B, jacobianQuaternion1B);

        final var rotPoint1C = Point3D.create();
        q.rotate(point1, rotPoint1C);

        final var rotPoint1D = q.rotate(point1);

        final var rotPoint1E = matrixRot.rotate(point1);

        final var jacobianPoint2A = new Matrix(3, 3);
        final var jacobianQuaternion2A = new Matrix(3, 4);
        final var rotPoint2A = Point3D.create();
        Quaternion.rotate(q, point2, rotPoint2A, jacobianPoint2A, jacobianQuaternion2A);

        final var rotPoint2B = Point3D.create();
        final var jacobianPoint2B = new Matrix(3, 3);
        final var jacobianQuaternion2B = new Matrix(3, 4);
        q.rotate(point2, rotPoint2B, jacobianPoint2B, jacobianQuaternion2B);

        final var rotPoint2C = Point3D.create();
        q.rotate(point2, rotPoint2C);

        final var rotPoint2D = q.rotate(point2);

        final var rotPoint2E = matrixRot.rotate(point2);

        final var jacobianPoint3A = new Matrix(3, 3);
        final var jacobianQuaternion3A = new Matrix(3, 4);
        final var rotPoint3A = Point3D.create();
        Quaternion.rotate(q, point3, rotPoint3A, jacobianPoint3A, jacobianQuaternion3A);

        final var rotPoint3B = Point3D.create();
        final var jacobianPoint3B = new Matrix(3, 3);
        final var jacobianQuaternion3B = new Matrix(3, 4);
        q.rotate(point3, rotPoint3B, jacobianPoint3B, jacobianQuaternion3B);

        final var rotPoint3C = Point3D.create();
        q.rotate(point3, rotPoint3C);

        final var rotPoint3D = q.rotate(point3);

        final var rotPoint3E = matrixRot.rotate(point3);

        // check that rotated points A, B, C, D, E are equal
        assertTrue(rotPoint1A.equals(rotPoint1B, ABSOLUTE_ERROR));
        assertTrue(rotPoint1B.equals(rotPoint1C, ABSOLUTE_ERROR));
        assertTrue(rotPoint1C.equals(rotPoint1D, ABSOLUTE_ERROR));
        assertTrue(rotPoint1D.equals(rotPoint1E, ABSOLUTE_ERROR));
        assertTrue(rotPoint1E.equals(rotPoint1A, ABSOLUTE_ERROR));

        assertTrue(rotPoint2A.equals(rotPoint2B, ABSOLUTE_ERROR));
        assertTrue(rotPoint2B.equals(rotPoint2C, ABSOLUTE_ERROR));
        assertTrue(rotPoint2C.equals(rotPoint2D, ABSOLUTE_ERROR));
        assertTrue(rotPoint2D.equals(rotPoint2E, ABSOLUTE_ERROR));
        assertTrue(rotPoint2E.equals(rotPoint2A, ABSOLUTE_ERROR));

        assertTrue(rotPoint3A.equals(rotPoint3B, ABSOLUTE_ERROR));
        assertTrue(rotPoint3B.equals(rotPoint3C, ABSOLUTE_ERROR));
        assertTrue(rotPoint3C.equals(rotPoint3D, ABSOLUTE_ERROR));
        assertTrue(rotPoint3D.equals(rotPoint3E, ABSOLUTE_ERROR));
        assertTrue(rotPoint3D.equals(rotPoint3A, ABSOLUTE_ERROR));

        // check that points have been correctly rotated
        final var point1Mat = Matrix.newFromArray(point1.asArray(), true);
        final var point2Mat = Matrix.newFromArray(point2.asArray(), true);
        final var point3Mat = Matrix.newFromArray(point3.asArray(), true);
        final var r = q.asHomogeneousMatrix();
        final var rotPoint1Mat = r.multiplyAndReturnNew(point1Mat);
        final var rotPoint2Mat = r.multiplyAndReturnNew(point2Mat);
        final var rotPoint3Mat = r.multiplyAndReturnNew(point3Mat);

        // check correctness
        var scaleX = rotPoint1A.getHomX() / rotPoint1Mat.getElementAtIndex(0);
        var scaleY = rotPoint1A.getHomY() / rotPoint1Mat.getElementAtIndex(1);
        var scaleZ = rotPoint1A.getHomZ() / rotPoint1Mat.getElementAtIndex(2);
        var scaleW = rotPoint1A.getHomW() / rotPoint1Mat.getElementAtIndex(3);
        assertEquals(scaleX, scaleY, ABSOLUTE_ERROR);
        assertEquals(scaleY, scaleZ, ABSOLUTE_ERROR);
        assertEquals(scaleZ, scaleW, ABSOLUTE_ERROR);
        assertEquals(scaleW, scaleX, ABSOLUTE_ERROR);

        scaleX = rotPoint2A.getHomX() / rotPoint2Mat.getElementAtIndex(0);
        scaleY = rotPoint2A.getHomY() / rotPoint2Mat.getElementAtIndex(1);
        scaleZ = rotPoint2A.getHomZ() / rotPoint2Mat.getElementAtIndex(2);
        scaleW = rotPoint2A.getHomW() / rotPoint2Mat.getElementAtIndex(3);
        assertEquals(scaleX, scaleY, ABSOLUTE_ERROR);
        assertEquals(scaleY, scaleZ, ABSOLUTE_ERROR);
        assertEquals(scaleZ, scaleW, ABSOLUTE_ERROR);
        assertEquals(scaleW, scaleX, ABSOLUTE_ERROR);

        scaleX = rotPoint3A.getHomX() / rotPoint3Mat.getElementAtIndex(0);
        scaleY = rotPoint3A.getHomY() / rotPoint3Mat.getElementAtIndex(1);
        scaleZ = rotPoint3A.getHomZ() / rotPoint3Mat.getElementAtIndex(2);
        scaleW = rotPoint3A.getHomW() / rotPoint3Mat.getElementAtIndex(3);
        assertEquals(scaleX, scaleY, ABSOLUTE_ERROR);
        assertEquals(scaleY, scaleZ, ABSOLUTE_ERROR);
        assertEquals(scaleZ, scaleW, ABSOLUTE_ERROR);
        assertEquals(scaleW, scaleX, ABSOLUTE_ERROR);

        // ensure that points where correctly rotated using inhomogeneous
        // coordinates
        final var inhomPoint = new Matrix(INHOM_COORDS, 1);
        inhomPoint.setElementAtIndex(0, point1.getInhomX());
        inhomPoint.setElementAtIndex(1, point1.getInhomY());
        inhomPoint.setElementAtIndex(2, point1.getInhomZ());
        final var inhomR = q.asInhomogeneousMatrix();
        final var inhomRotPoint = inhomR.multiplyAndReturnNew(inhomPoint);
        final var rotP = Point3D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES, inhomRotPoint.toArray());
        assertTrue(rotP.equals(rotPoint1A, ABSOLUTE_ERROR));

        final var rotPlaneA = q.rotate(plane);
        final var rotPlaneB = new Plane();
        q.rotate(plane, rotPlaneB);

        // check both rotated lines are equal
        var scaleA = rotPlaneA.getA() / rotPlaneB.getA();
        var scaleB = rotPlaneA.getB() / rotPlaneB.getB();
        var scaleC = rotPlaneA.getC() / rotPlaneB.getC();
        var scaleD = rotPlaneA.getD() / rotPlaneB.getD();

        assertEquals(scaleA, scaleB, ABSOLUTE_ERROR);
        assertEquals(scaleB, scaleC, ABSOLUTE_ERROR);
        assertEquals(scaleC, scaleD, ABSOLUTE_ERROR);
        assertEquals(scaleD, scaleA, ABSOLUTE_ERROR);

        // check plane has been correctly rotated by ensuring that rotated points
        // belong into rotated line
        assertTrue(rotPlaneA.isLocus(rotPoint1A, ABSOLUTE_ERROR));
        assertTrue(rotPlaneA.isLocus(rotPoint1B, ABSOLUTE_ERROR));
        assertTrue(rotPlaneA.isLocus(rotPoint2A, ABSOLUTE_ERROR));
        assertTrue(rotPlaneA.isLocus(rotPoint2B, ABSOLUTE_ERROR));
        assertTrue(rotPlaneA.isLocus(rotPoint3A, ABSOLUTE_ERROR));
        assertTrue(rotPlaneA.isLocus(rotPoint3B, ABSOLUTE_ERROR));

        // and by ensuring that rotated plane follow appropriate equation
        final var planeMat = Matrix.newFromArray(plane.asArray(), true);
        final var rotPlaneMat = r.multiplyAndReturnNew(planeMat);

        scaleA = rotPlaneA.getA() / rotPlaneMat.getElementAtIndex(0);
        scaleB = rotPlaneA.getB() / rotPlaneMat.getElementAtIndex(1);
        scaleC = rotPlaneA.getC() / rotPlaneMat.getElementAtIndex(2);
        scaleD = rotPlaneA.getD() / rotPlaneMat.getElementAtIndex(3);

        assertEquals(scaleA, scaleB, ABSOLUTE_ERROR);
        assertEquals(scaleB, scaleC, ABSOLUTE_ERROR);
        assertEquals(scaleC, scaleD, ABSOLUTE_ERROR);
        assertEquals(scaleD, scaleA, ABSOLUTE_ERROR);
    }

    @Test
    void setFromMatrixRotation_whenValid_matrixRotationToQuaternionMatches() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        final var roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var matrixRot = new MatrixRotation3D();
        matrixRot.setRollPitchYaw(roll, pitch, yaw);

        final var q1 = new Quaternion();

        // test
        Quaternion.matrixRotationToQuaternion(matrixRot.internalMatrix, q1);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(matrixRot, q1);

        // Force IllegalArgumentException
        final var m = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.matrixRotationToQuaternion(m, q1));

        // test
        final var q2 = new Quaternion();
        Quaternion.matrixRotationToQuaternion(matrixRot, q2);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(matrixRot, q2);

        // test
        final var q3 = new Quaternion();
        q3.setFromMatrixRotation(matrixRot.internalMatrix);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(matrixRot, q3);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> q3.setFromMatrixRotation(m));

        // test
        final var q4 = new Quaternion();
        q4.setFromMatrixRotation(matrixRot);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(matrixRot, q4);
    }

    @Test
    void rotationVectorToRotationAxisAndAngle_whenValid_returnsExpectedValues() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var rotationVector = ArrayUtils.multiplyByScalarAndReturnNew(axis, theta);

        final var jacobianAlpha = new Matrix(1, 3);
        final var jacobianRotationVector = new Matrix(3, 3);

        final var axis2 = new double[axis.length];
        final var theta2 = Quaternion.rotationVectorToRotationAxisAndAngle(rotationVector, axis2, jacobianAlpha,
                jacobianRotationVector);

        assertArrayEquals(axis, axis2, ABSOLUTE_ERROR);
        assertEquals(theta, theta2, ABSOLUTE_ERROR);

        assertArrayEquals(jacobianAlpha.getBuffer(), axis, ABSOLUTE_ERROR);

        assertEquals(1 / theta - axis[0] * axis[0] / theta,
                jacobianRotationVector.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(-axis[0] / theta * axis[1],
                jacobianRotationVector.getElementAt(1, 0), ABSOLUTE_ERROR);
        assertEquals(-axis[0] / theta * axis[2],
                jacobianRotationVector.getElementAt(2, 0), ABSOLUTE_ERROR);

        assertEquals(-axis[0] / theta * axis[1],
                jacobianRotationVector.getElementAt(0, 1), ABSOLUTE_ERROR);
        assertEquals(1 / theta - axis[1] * axis[1] / theta,
                jacobianRotationVector.getElementAt(1, 1), ABSOLUTE_ERROR);
        assertEquals(-axis[1] / theta * axis[2],
                jacobianRotationVector.getElementAt(2, 1), ABSOLUTE_ERROR);

        assertEquals(-axis[0] / theta * axis[2],
                jacobianRotationVector.getElementAt(0, 2), ABSOLUTE_ERROR);
        assertEquals(-axis[1] / theta * axis[2],
                jacobianRotationVector.getElementAt(1, 2), ABSOLUTE_ERROR);
        assertEquals(1 / theta - axis[2] * axis[2] / theta,
                jacobianRotationVector.getElementAt(2, 2), ABSOLUTE_ERROR);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.rotationVectorToRotationAxisAndAngle(new double[1], axis2, jacobianAlpha,
                        jacobianRotationVector));
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.rotationVectorToRotationAxisAndAngle(rotationVector, new double[1], jacobianAlpha,
                        jacobianRotationVector));
        final var m = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.rotationVectorToRotationAxisAndAngle(rotationVector, axis2, m,
                        jacobianRotationVector));
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.rotationVectorToRotationAxisAndAngle(rotationVector, axis2, jacobianAlpha, m));

        final var axis3 = new double[axis.length];
        final var theta3 = Quaternion.rotationVectorToRotationAxisAndAngle(rotationVector, axis3);

        assertArrayEquals(axis, axis3, ABSOLUTE_ERROR);
        assertEquals(theta, theta3, ABSOLUTE_ERROR);
    }

    @Test
    void rotationVectorToQuaternion_whenValid_returnsExpectedQuaternion() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var rotationVector = ArrayUtils.multiplyByScalarAndReturnNew(axis, theta);

        final var q1 = new Quaternion();
        final var jacobian1 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_ANGLES);

        Quaternion.rotationVectorToQuaternion(rotationVector, q1, jacobian1);

        // check correctness
        var rotationVector2 = new double[Quaternion.N_ANGLES];
        q1.toRotationVector(rotationVector2);
        assertArrayEquals(rotationVector, rotationVector2, ABSOLUTE_ERROR);

        if (theta < Quaternion.LARGE_AXIS_NORM_THRESHOLD) {
            assertEquals(-0.25 * rotationVector[0], jacobian1.getElementAt(0, 0), ABSOLUTE_ERROR);
            assertEquals(-0.25 * rotationVector[1], jacobian1.getElementAt(1, 0), ABSOLUTE_ERROR);
            assertEquals(-0.25 * rotationVector[2], jacobian1.getElementAt(2, 0), ABSOLUTE_ERROR);

            assertEquals(0.5, jacobian1.getElementAt(0, 1), 0.0);
            assertEquals(0.0, jacobian1.getElementAt(1, 1), 0.0);
            assertEquals(0.0, jacobian1.getElementAt(2, 1), 0.0);

            assertEquals(0.0, jacobian1.getElementAt(0, 2), 0.0);
            assertEquals(0.5, jacobian1.getElementAt(1, 2), 0.0);
            assertEquals(0.0, jacobian1.getElementAt(2, 2), 0.0);

            assertEquals(0.0, jacobian1.getElementAt(0, 3), 0.0);
            assertEquals(0.0, jacobian1.getElementAt(1, 3), 0.0);
            assertEquals(0.5, jacobian1.getElementAt(2, 3), 0.0);
        } else {
            final var jacobianAlpha = new Matrix(1, Quaternion.N_ANGLES);
            final var jacobianRotationVector = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
            Quaternion.rotationVectorToRotationAxisAndAngle(rotationVector, axis, jacobianAlpha,
                    jacobianRotationVector);

            final var jacobianOfTheta = new Matrix(Quaternion.N_PARAMS, 1);
            final var jacobianOfAxis = new Matrix(Quaternion.N_PARAMS, Quaternion.N_ANGLES);
            final var tmp = new Quaternion();
            tmp.setFromAxisAndRotation(axis, theta, jacobianOfTheta, jacobianOfAxis);

            final var jacobian2 = jacobianOfTheta.multiplyAndReturnNew(
                    jacobianAlpha).addAndReturnNew(jacobianOfAxis.multiplyAndReturnNew(jacobianRotationVector));

            assertTrue(jacobian1.equals(jacobian2, ABSOLUTE_ERROR));
        }

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.rotationVectorToQuaternion(new double[1], q1, jacobian1));
        final var m = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> Quaternion.rotationVectorToQuaternion(rotationVector, q1,
                m));

        final var q2 = new Quaternion();
        Quaternion.rotationVectorToQuaternion(rotationVector, q2);

        // check correctness
        rotationVector2 = new double[Quaternion.N_ANGLES];
        q2.toRotationVector(rotationVector2);
        assertArrayEquals(rotationVector, rotationVector2, ABSOLUTE_ERROR);

        // check correctness of jacobian
        final var q3 = new Quaternion();
        final var jacobian2 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_ANGLES);

        Quaternion.rotationVectorToQuaternion(rotationVector, q3, jacobian2);

        // check rotation vector variation
        final var diff = new double[3];
        randomizer.fill(diff, -JACOBIAN_ERROR, JACOBIAN_ERROR);
        rotationVector2 = ArrayUtils.sumAndReturnNew(rotationVector, diff);

        final var q4 = new Quaternion();
        Quaternion.rotationVectorToQuaternion(rotationVector2, q4);

        final var diffResult = new double[]{
                q4.getA() - q3.getA(),
                q4.getB() - q3.getB(),
                q4.getC() - q3.getC(),
                q4.getD() - q3.getD()
        };
        final var diffResult2 = jacobian2.multiplyAndReturnNew(Matrix.newFromArray(diff)).toArray();
        assertArrayEquals(diffResult, diffResult2, ABSOLUTE_ERROR);
    }

    @Test
    void setFromRotationVector_whenValid_setsExpectedQuaternion() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var rotationVector = ArrayUtils.multiplyByScalarAndReturnNew(axis, theta);

        final var q = new Quaternion();

        // set value
        q.setFromRotationVector(rotationVector);

        // check correctness
        final var rotationVector2 = new double[Quaternion.N_ANGLES];
        q.toRotationVector(rotationVector2);
        assertArrayEquals(rotationVector, rotationVector2, ABSOLUTE_ERROR);
    }

    @Test
    void rotationVectorToMatrixRotation_whenValid_returnsExpectedRotation() throws AlgebraException, RotationException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var rotationVector = ArrayUtils.multiplyByScalarAndReturnNew(axis, theta);

        final var m = new Matrix(MatrixRotation3D.ROTATION3D_INHOM_MATRIX_ROWS,
                MatrixRotation3D.ROTATION3D_INHOM_MATRIX_COLS);

        Quaternion.rotationVectorToMatrixRotation(rotationVector, m);

        final var matrixRot = new MatrixRotation3D();
        Quaternion.rotationVectorToMatrixRotation(rotationVector, matrixRot);

        // check correctness
        assertEquals(m, matrixRot.internalMatrix);

        final var axis2 = matrixRot.getRotationAxis();
        final var theta2 = matrixRot.getRotationAngle();

        for (var i = 0; i < axis.length; i++) {
            assertEquals(Math.abs(axis[i]), Math.abs(axis2[i]), ABSOLUTE_ERROR);
        }
        assertEquals(Math.abs(theta), Math.abs(theta2), ABSOLUTE_ERROR);
    }

    /**
     * For any angle, the left Jacobian equals the central difference of {@code exp(d + h) exp(d)'}.
     */
    @Test
    void rotationVectorToLeftJacobian_whenAnyAngle_equalsCentralDifference() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var result = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        for (var i = 0; i < LEFT_JACOBIAN_TIMES; i++) {
            final var direction = randomDirection(randomizer);
            for (final var angle : leftJacobianAngles(randomizer)) {
                final var rotationVector = ArrayUtils.multiplyByScalarAndReturnNew(direction, angle);

                Quaternion.rotationVectorToLeftJacobian(rotationVector, result);

                final var expected = numericalLeftJacobian(rotationVector);
                assertTrue(result.equals(expected, LEFT_JACOBIAN_NUMERICAL_ERROR), "angle: " + angle);
            }
        }
    }

    /**
     * A null rotation vector gives exactly the identity, replacing any previous value of the result.
     */
    @Test
    void rotationVectorToLeftJacobian_whenNullVector_returnsExactIdentity() throws AlgebraException {
        final var result = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        result.initialize(UNTOUCHED);

        Quaternion.rotationVectorToLeftJacobian(new double[Quaternion.N_ANGLES], result);

        assertTrue(result.equals(Matrix.identity(Quaternion.N_ANGLES, Quaternion.N_ANGLES), 0.0));
    }

    /**
     * Vectors not having length 3 and matrices not being 3x3 are rejected without modifying the result.
     */
    @Test
    void rotationVectorToLeftJacobian_whenInvalidSizes_throwsIllegalArgumentException() throws AlgebraException {
        final var result = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        result.initialize(UNTOUCHED);
        final var untouched = new Matrix(result);

        for (final var length : new int[]{Quaternion.N_ANGLES - 1, Quaternion.N_ANGLES + 1}) {
            final var rotationVector = new double[length];
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.rotationVectorToLeftJacobian(rotationVector, result));
        }
        assertEquals(untouched, result);

        final var rotationVector = new double[Quaternion.N_ANGLES];
        final var invalidResults = new Matrix[]{
                new Matrix(Quaternion.N_ANGLES - 1, Quaternion.N_ANGLES),
                new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES - 1),
                new Matrix(Quaternion.N_ANGLES + 1, Quaternion.N_ANGLES + 1)
        };
        for (final var invalid : invalidResults) {
            invalid.initialize(UNTOUCHED);
            final var copy = new Matrix(invalid);

            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.rotationVectorToLeftJacobian(rotationVector, invalid));
            assertEquals(copy, invalid);
        }
    }

    /**
     * Repeated calls allocate no memory, for angles on both sides of the series threshold.
     */
    @Test
    void rotationVectorToLeftJacobian_whenCalledRepeatedly_allocatesNoMemory() throws AlgebraException {
        final var bean = allocationBean();
        final var direction = randomDirection(new UniformRandomizer());
        final var small = ArrayUtils.multiplyByScalarAndReturnNew(direction, LEFT_JACOBIAN_THRESHOLD_ANGLE / 2.0);
        final var large = ArrayUtils.multiplyByScalarAndReturnNew(direction, 1.0);
        final var result = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);

        for (var i = 0; i < WARM_UP_CALLS; i++) {
            Quaternion.rotationVectorToLeftJacobian(i % 2 == 0 ? small : large, result);
        }
        final var before = bean.getCurrentThreadAllocatedBytes();
        for (var i = 0; i < MEASURED_CALLS; i++) {
            Quaternion.rotationVectorToLeftJacobian(i % 2 == 0 ? small : large, result);
        }
        final var allocated = bean.getCurrentThreadAllocatedBytes() - before;

        // less than one byte per call, to ignore unrelated allocations of the JVM
        assertTrue(allocated < MEASURED_CALLS, "allocated bytes: " + allocated);
    }

    /**
     * The input rotation vector is left bit for bit unchanged.
     */
    @Test
    void rotationVectorToLeftJacobian_whenValid_doesNotModifyRotationVector() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var direction = randomDirection(randomizer);
        final var result = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        for (final var angle : leftJacobianAngles(randomizer)) {
            final var rotationVector = ArrayUtils.multiplyByScalarAndReturnNew(direction, angle);
            final var copy = Arrays.copyOf(rotationVector, rotationVector.length);

            Quaternion.rotationVectorToLeftJacobian(rotationVector, result);

            assertArrayEquals(copy, rotationVector, 0.0);
        }
    }

    /**
     * For any angle {@code J(d) = exp(d) J(-d)}, {@code J(-d) = J(d)'} and {@code J(d) d = d}, and the result is
     * continuous across the series threshold.
     */
    @Test
    void rotationVectorToLeftJacobian_whenAnyAngle_satisfiesRotationIdentity() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var below = LEFT_JACOBIAN_THRESHOLD_ANGLE * (1.0 - LEFT_JACOBIAN_THRESHOLD_OFFSET);
        final var above = LEFT_JACOBIAN_THRESHOLD_ANGLE * (1.0 + LEFT_JACOBIAN_THRESHOLD_OFFSET);
        for (var i = 0; i < LEFT_JACOBIAN_TIMES; i++) {
            final var direction = randomDirection(randomizer);
            for (final var angle : leftJacobianAngles(randomizer)) {
                assertLeftJacobianIdentities(ArrayUtils.multiplyByScalarAndReturnNew(direction, angle));
            }

            final var rotationVectorBelow = ArrayUtils.multiplyByScalarAndReturnNew(direction, below);
            final var rotationVectorAbove = ArrayUtils.multiplyByScalarAndReturnNew(direction, above);
            assertLeftJacobianIdentities(rotationVectorBelow);
            assertLeftJacobianIdentities(rotationVectorAbove);

            final var resultBelow = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
            Quaternion.rotationVectorToLeftJacobian(rotationVectorBelow, resultBelow);
            final var resultAbove = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
            Quaternion.rotationVectorToLeftJacobian(rotationVectorAbove, resultAbove);
            assertTrue(resultBelow.equals(resultAbove, LEFT_JACOBIAN_CONTINUITY_ERROR));
        }
    }

    @Test
    void getType_whenCreated_returnsExpectedType() {
        final var q = new Quaternion();
        assertEquals(Rotation3DType.QUATERNION, q.getType());
    }

    @Test
    void setAxisAndRotation_whenValid_getRotationAxisAndAngleReturnSameValues() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q = new Quaternion();
        q.setAxisAndRotation(axis[0], axis[1], axis[2], theta);

        // check correctness
        final var axis2 = new double[Quaternion.N_ANGLES];
        q.rotationAxis(axis2);

        assertArrayEquals(axis, axis2, ABSOLUTE_ERROR);
        assertEquals(theta, q.getRotationAngle(), ABSOLUTE_ERROR);
    }

    @Test
    void asInhomogeneousMatrix_whenValid_returnsExpectedMatrix() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q = new Quaternion(axis, theta);
        final var rot = new MatrixRotation3D(axis, theta);

        var m1 = q.asInhomogeneousMatrix();
        var m2 = rot.asInhomogeneousMatrix();
        assertTrue(m1.equals(m2, ABSOLUTE_ERROR));

        m1 = new Matrix(MatrixRotation3D.ROTATION3D_INHOM_MATRIX_ROWS, MatrixRotation3D.ROTATION3D_INHOM_MATRIX_COLS);
        m2 = new Matrix(MatrixRotation3D.ROTATION3D_INHOM_MATRIX_ROWS, MatrixRotation3D.ROTATION3D_INHOM_MATRIX_COLS);

        q.asInhomogeneousMatrix(m1);
        rot.asInhomogeneousMatrix(m2);

        assertTrue(m1.equals(m2, ABSOLUTE_ERROR));
    }

    @Test
    void asHomogeneousMatrix_whenValid_returnsExpectedMatrix() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q = new Quaternion(axis, theta);
        final var rot = new MatrixRotation3D(axis, theta);

        var m1 = q.asHomogeneousMatrix();
        var m2 = rot.asHomogeneousMatrix();
        assertTrue(m1.equals(m2, ABSOLUTE_ERROR));

        m1 = new Matrix(MatrixRotation3D.ROTATION3D_HOM_MATRIX_ROWS, MatrixRotation3D.ROTATION3D_HOM_MATRIX_COLS);
        m2 = new Matrix(MatrixRotation3D.ROTATION3D_HOM_MATRIX_ROWS, MatrixRotation3D.ROTATION3D_HOM_MATRIX_COLS);

        q.asHomogeneousMatrix(m1);
        rot.asHomogeneousMatrix(m2);

        assertTrue(m1.equals(m2, ABSOLUTE_ERROR));
    }

    @Test
    void fromInhomogeneousMatrix_whenValid_setsExpectedRotation() throws AlgebraException, InvalidRotationMatrixException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0,
                2, 0);

        final var q1 = new Quaternion(axis, theta);
        final var m1 = q1.asInhomogeneousMatrix();

        final var q2 = new Quaternion();
        q2.fromInhomogeneousMatrix(m1);

        // check correctness
        assertEquals(q1, q2);
        assertTrue(m1.equals(q2.asInhomogeneousMatrix(), ABSOLUTE_ERROR));
    }

    @Test
    void fromHomogeneousMatrix_whenValid_setsExpectedRotation() throws AlgebraException, InvalidRotationMatrixException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q1 = new Quaternion(axis, theta);
        final var m1 = q1.asHomogeneousMatrix();

        final var q2 = new Quaternion();
        q2.fromHomogeneousMatrix(m1);

        // check correctness
        assertEquals(q1, q2);
        assertTrue(m1.equals(q2.asHomogeneousMatrix(), ABSOLUTE_ERROR));
    }

    @Test
    void inverse_whenValid_returnsInverseQuaternion() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q = new Quaternion(axis, theta);
        final var invQ1 = new Quaternion();
        Quaternion.inverse(q, invQ1);

        final var invQ2 = Quaternion.inverseAndReturnNew(q);

        final var invQ3 = new Quaternion();
        q.inverse(invQ3);

        final var invQ4 = q.inverseAndReturnNew();

        // check correctness
        assertEquals(invQ1, invQ2);
        assertEquals(invQ2, invQ3);
        assertEquals(invQ3, invQ4);
        assertEquals(invQ4, invQ1);

        final var prodQ = q.multiplyAndReturnNew(invQ1);

        assertEquals(1.0, prodQ.getA(), ABSOLUTE_ERROR);
        assertEquals(0.0, prodQ.getB(), ABSOLUTE_ERROR);
        assertEquals(0.0, prodQ.getC(), ABSOLUTE_ERROR);
        assertEquals(0.0, prodQ.getD(), ABSOLUTE_ERROR);

        final var point = new HomogeneousPoint3D();
        point.setInhomogeneousCoordinates(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        // rotate point
        final var rotPoint = q.rotate(point);

        // rotate with inverse quaternion
        final var point2 = invQ1.rotate(rotPoint);

        // check that both points are equal
        assertTrue(point.equals(point2, ABSOLUTE_ERROR));

        // inverse q
        q.inverse();

        // rotate again rotated point
        final var point3 = q.rotate(rotPoint);

        // check that both points are equal
        assertTrue(point.equals(point3, ABSOLUTE_ERROR));
    }

    @Test
    void inverseRotation_whenValid_returnsInverseRotation() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q = new Quaternion(axis, theta);

        final var invQ1 = q.inverseRotationAndReturnNew();
        final var invQ2 = new Quaternion();
        q.inverseRotation(invQ2);
        final var invRot = new MatrixRotation3D();
        q.inverseRotation(invRot);

        // check correctness
        assertEquals(invQ1, invQ2);
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(invQ2, invRot);
        assertEquals(invRot, invQ1);

        final var prodQ = q.multiplyAndReturnNew(invQ2);

        assertEquals(1.0, prodQ.getA(), ABSOLUTE_ERROR);
        assertEquals(0.0, prodQ.getB(), ABSOLUTE_ERROR);
        assertEquals(0.0, prodQ.getC(), ABSOLUTE_ERROR);
        assertEquals(0.0, prodQ.getD(), ABSOLUTE_ERROR);

        final var point = new HomogeneousPoint3D();
        point.setInhomogeneousCoordinates(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        // rotate point
        final var rotPoint = q.rotate(point);

        // rotate with inverse quaternion
        final var point2 = invQ2.rotate(rotPoint);

        // check that both points are equal
        assertTrue(point.equals(point2, ABSOLUTE_ERROR));

        // inverse q
        q.inverseRotation();

        // rotate again rotated point
        final var point3 = q.rotate(rotPoint);

        // check that both points are equal
        assertTrue(point.equals(point3, ABSOLUTE_ERROR));
    }

    @Test
    void combine_whenValid_returnsComposedRotation() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var roll1 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw1 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var roll2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var q1 = new Quaternion(roll1, pitch1, yaw1);
        final var q2 = new Quaternion(roll2, pitch2, yaw2);

        final var q = new Quaternion();
        Quaternion.combine(q1, q2, q);

        assertTrue(q.asInhomogeneousMatrix().equals(q1.asInhomogeneousMatrix()
                        .multiplyAndReturnNew(q2.asInhomogeneousMatrix()), ABSOLUTE_ERROR));

        final var q3 = q.combineAndReturnNew(q2);
        assertTrue(q3.asInhomogeneousMatrix().equals(q.asInhomogeneousMatrix()
                        .multiplyAndReturnNew(q2.asInhomogeneousMatrix()), ABSOLUTE_ERROR));

        final var rot2 = q2.toMatrixRotation();
        final var rot3 = q.combineAndReturnNew(rot2);

        assertEquals(q3, rot3);

        q1.combine(q2);
        assertEquals(q1, q);

        q.combine(rot2);
        assertEquals(q3, q);
    }

    @Test
    void fromRotation_whenValid_setsEquivalentRotation() throws AlgebraException, RotationException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var matrixRot = new MatrixRotation3D(axis, theta);
        final var axisRot = new AxisRotation3D(axis, theta);
        final var qRot = new Quaternion(axis, theta);

        // from matrix rotation
        var q = new Quaternion();
        q.fromRotation(matrixRot);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(q, matrixRot);
        assertArrayEquals(axis, q.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, q.getRotationAngle(), ABSOLUTE_ERROR);

        // from axis rotation
        q = new Quaternion();
        q.fromRotation(axisRot);

        // check correctness
        //noinspection AssertBetweenInconvertibleTypes
        assertEquals(q, axisRot);
        assertArrayEquals(axis, q.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, q.getRotationAngle(), ABSOLUTE_ERROR);

        // from quaternion
        q = new Quaternion();
        q.fromRotation(qRot);

        // check correctness
        assertEquals(q, qRot);
        assertArrayEquals(axis, q.getRotationAxis(), ABSOLUTE_ERROR);
        assertEquals(theta, q.getRotationAngle(), ABSOLUTE_ERROR);
    }

    @Test
    void toQuaternion_whenValid_returnsEquivalentQuaternion() throws AlgebraException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q1 = new Quaternion(axis, theta);
        final var q2 = new Quaternion();
        q1.toQuaternion(q2);

        assertEquals(q1, q2);
    }

    @Test
    void normalize_whenNotNormalized_normalizesValues() throws AlgebraException, RotationException {
        final var randomizer = new UniformRandomizer();
        final var theta = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        // Find any 3 orthogonal vectors, 1st will be axis of rotation, and
        // the remaining two will lie on the rotation plane and will be used
        // to test theta angle

        // To find 3 orthogonal vectors, we use V matrix of a singular
        // decomposition of any Nx3 matrix
        final var aM = Matrix.createWithUniformRandomValues(1, ROTATION_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(aM);

        decomposer.decompose();

        final var vMatrix = decomposer.getV();

        // axis of rotation
        final var axis = vMatrix.getSubmatrixAsArray(0, 0, 2, 0);

        final var q1 = new Quaternion(axis, theta);
        final var q2 = new Quaternion(axis, theta);
        assertFalse(q1.isNormalized());
        assertFalse(q2.isNormalized());

        // normalize
        q1.normalize();
        q1.normalize();

        // after normalization both quaternions are equivalent
        assertTrue(q1.equals(q2, ABSOLUTE_ERROR));

        assertEquals(1.0,
                Math.sqrt(q1.getA() * q1.getA() + q1.getB() * q1.getB() + q1.getC() * q1.getC()
                        + q1.getD() * q1.getD()), ABSOLUTE_ERROR);

        assertTrue(q1.isNormalized());
        assertFalse(q2.isNormalized());


        // normalize with jacobian
        final var q3 = new Quaternion(axis, theta);
        assertFalse(q3.isNormalized());
        final var a = q3.getA();
        final var b = q3.getB();
        final var c = q3.getC();
        final var d = q3.getD();
        final var norm = Math.sqrt(a * a + b * b + c * c + d * d);

        final var jacobian = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
        q3.normalize(jacobian);

        // check correctness
        assertTrue(q3.equals(q2, ABSOLUTE_ERROR));

        assertEquals(1.0,
                Math.sqrt(q3.getA() * q3.getA() + q3.getB() * q3.getB() + q3.getC() * q3.getC()
                        + q3.getD() * q3.getD()), ABSOLUTE_ERROR);

        assertTrue(q3.isNormalized());
        assertFalse(q2.isNormalized());

        // check jacobian
        final var norm3 = norm * norm * norm;

        final var jacobian2 = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);

        jacobian2.setElementAtIndex(0, (b * b + c * c + d * d) / norm3);
        jacobian2.setElementAtIndex(1, -a / norm3 * b);
        jacobian2.setElementAtIndex(2, -a / norm3 * c);
        jacobian2.setElementAtIndex(3, -a / norm3 * d);

        jacobian2.setElementAtIndex(4, -a / norm3 * b);
        jacobian2.setElementAtIndex(5, (a * a + c * c + d * d) / norm3);
        jacobian2.setElementAtIndex(6, -b / norm3 * c);
        jacobian2.setElementAtIndex(7, -b / norm3 * d);

        jacobian2.setElementAtIndex(8, -a / norm3 * c);
        jacobian2.setElementAtIndex(9, -b / norm3 * c);
        jacobian2.setElementAtIndex(10, (a * a + b * b + d * d) / norm3);
        jacobian2.setElementAtIndex(11, -c / norm3 * d);

        jacobian2.setElementAtIndex(12, -a / norm3 * d);
        jacobian2.setElementAtIndex(13, -b / norm3 * d);
        jacobian2.setElementAtIndex(14, -c / norm3 * d);
        jacobian2.setElementAtIndex(15, (a * a + b * b + c * c) / norm3);

        assertEquals(jacobian, jacobian2);

        // Force IllegalArgumentException
        final var m = new Matrix(1, 1);
        assertThrows(IllegalArgumentException.class, () -> q3.normalize(m));
    }

    @Test
    void slerp_whenValid_returnsInterpolatedQuaternion() throws RotationException {
        final var randomizer = new UniformRandomizer();
        final var roll1 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var yaw1 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var roll2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var pitch2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
        final var yaw2 = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

        final var q1 = new Quaternion(roll1, pitch1, yaw1);
        final var q2 = new Quaternion(roll2, pitch2, yaw2);

        final var q3a = q1.slerpAndReturnNew(q2, 0.0);
        final var q3b = new Quaternion();
        q1.slerp(q2, 0.0, q3b);
        final var q3c = Quaternion.slerpAndReturnNew(q1, q2, 0.0);
        final var q3d = new Quaternion();
        Quaternion.slerp(q1, q2, 0.0, q3d);

        assertTrue(q3a.equals(q1, ABSOLUTE_ERROR));
        assertTrue(q3b.equals(q1, ABSOLUTE_ERROR));
        assertTrue(q3c.equals(q1, ABSOLUTE_ERROR));
        assertTrue(q3d.equals(q1, ABSOLUTE_ERROR));

        final var q4a = q1.slerpAndReturnNew(q2, 1.0);
        final var q4b = new Quaternion();
        q1.slerp(q2, 1.0, q4b);
        final var q4c = Quaternion.slerpAndReturnNew(q1, q2, 1.0);
        final var q4d = new Quaternion();
        Quaternion.slerp(q1, q2, 1.0, q4d);

        assertTrue(q4a.equals(q2, ABSOLUTE_ERROR));
        assertTrue(q4b.equals(q2, ABSOLUTE_ERROR));
        assertTrue(q4c.equals(q2, ABSOLUTE_ERROR));
        assertTrue(q4d.equals(q2, ABSOLUTE_ERROR));

        final var q5a = q2.slerpAndReturnNew(q1, 0.0);
        final var q5b = new Quaternion();
        q2.slerp(q1, 0.0, q5b);
        final var q5c = Quaternion.slerpAndReturnNew(q2, q1, 0.0);
        final var q5d = new Quaternion();
        Quaternion.slerp(q2, q1, 0.0, q5d);

        assertTrue(q5a.equals(q2, ABSOLUTE_ERROR));
        assertTrue(q5b.equals(q2, ABSOLUTE_ERROR));
        assertTrue(q5c.equals(q2, ABSOLUTE_ERROR));
        assertTrue(q5d.equals(q2, ABSOLUTE_ERROR));

        final var q6a = q2.slerpAndReturnNew(q1, 1.0);
        final var q6b = new Quaternion();
        q2.slerp(q1, 1.0, q6b);
        final var q6c = Quaternion.slerpAndReturnNew(q2, q1, 1.0);
        final var q6d = new Quaternion();
        Quaternion.slerp(q2, q1, 1.0, q6d);

        assertTrue(q6a.equals(q1, ABSOLUTE_ERROR));
        assertTrue(q6b.equals(q1, ABSOLUTE_ERROR));
        assertTrue(q6c.equals(q1, ABSOLUTE_ERROR));
        assertTrue(q6d.equals(q1, ABSOLUTE_ERROR));

        final var result1 = new Quaternion();

        // use equal quaternions
        Quaternion.slerp(q1, q1, 0.0, result1);
        assertTrue(result1.equals(q1));

        Quaternion.slerp(q1, q1, 1.0, result1);
        assertTrue(result1.equals(q1));

        // force IllegalArgumentException
        final var result2 = new Quaternion();
        assertThrows(IllegalArgumentException.class, () -> Quaternion.slerp(q1, q2, -1.0, result2));
        assertThrows(IllegalArgumentException.class, () -> Quaternion.slerp(q1, q2, 2.0, result2));
        assertTrue(result2.equals(new Quaternion()));
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var a = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var b = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var c = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var d = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var q1 = new Quaternion(a, b, c, d);

        // check
        assertEquals(q1.getA(), a, 0.0);
        assertEquals(q1.getB(), b, 0.0);
        assertEquals(q1.getC(), c, 0.0);
        assertEquals(q1.getD(), d, 0.0);
        assertFalse(q1.isNormalized());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(q1);
        final var q2 = SerializationHelper.<Quaternion>deserialize(bytes);

        // check
        assertEquals(q1, q2);
        assertNotSame(q1, q2);
    }

    @Test
    void copy_whenCalledThroughBaseType_returnsEqualIndependentQuaternion() {
        final Rotation3D rotation = new Quaternion(1.0, 2.0, 3.0, 4.0);

        final var copy = rotation.copy();

        assertNotSame(rotation, copy);
        assertInstanceOf(Quaternion.class, copy);
        assertArrayEquals(new double[]{1.0, 2.0, 3.0, 4.0}, ((Quaternion) copy).getValues(), 0.0);

        ((Quaternion) rotation).setA(10.0);
        assertEquals(1.0, ((Quaternion) copy).getA(), 0.0);
    }

    @Test
    void copyFrom_whenNormalizedSource_copiesNormalizedFlag() {
        final var source = new Quaternion(1.0, 2.0, 3.0, 4.0);
        source.normalize();
        final var destination = new Quaternion();

        destination.copyFrom(source);

        assertTrue(destination.isNormalized());
        assertArrayEquals(source.getValues(), destination.getValues(), 0.0);

        final var notNormalized = new Quaternion(1.0, 2.0, 3.0, 4.0);
        destination.copyFrom(notNormalized);
        assertFalse(destination.isNormalized());
    }

    @Test
    void copyFrom_whenDifferentRotationType_throwsIllegalArgumentExceptionAndLeavesDestinationUnmodified() {
        final var destination = new Quaternion(1.0, 2.0, 3.0, 4.0);

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(new AxisRotation3D()));
        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(new MatrixRotation3D()));
        assertArrayEquals(new double[]{1.0, 2.0, 3.0, 4.0}, destination.getValues(), 0.0);
    }

    @Test
    void copyFrom_whenNullOrSelf_throwsNullPointerExceptionOrHasNoEffect() {
        final var q = new Quaternion(1.0, 2.0, 3.0, 4.0);

        assertThrows(NullPointerException.class, () -> q.copyFrom(null));
        q.copyFrom(q);

        assertArrayEquals(new double[]{1.0, 2.0, 3.0, 4.0}, q.getValues(), 0.0);
    }

    @Test
    void copyTo_whenQuaternionAndRotation3DOverloads_giveSameResult() {
        final var source = new Quaternion(1.0, 2.0, 3.0, 4.0);
        source.normalize();
        final var viaQuaternion = new Quaternion();
        final var viaRotation3D = new Quaternion();

        source.copyTo(viaQuaternion);
        source.copyTo((Rotation3D) viaRotation3D);

        assertArrayEquals(viaQuaternion.getValues(), viaRotation3D.getValues(), 0.0);
        assertEquals(viaQuaternion.isNormalized(), viaRotation3D.isNormalized());
        assertThrows(NullPointerException.class, () -> source.copyTo((Rotation3D) null));
        assertThrows(IllegalArgumentException.class, () -> source.copyTo((Rotation3D) new AxisRotation3D()));
    }

    @Test
    void constructor_whenConversionFromRotation3D_stillWorks() {
        final var axis = new AxisRotation3D(0.0, 0.0, 1.0, 0.5);

        final var q = new Quaternion(axis);
        final var copy = new Quaternion(q);

        assertEquals(0.5, q.getRotationAngle(), ABSOLUTE_ERROR);
        assertArrayEquals(q.getValues(), copy.getValues(), 0.0);
    }

    /**
     * Arguments, unit or not, keep the same bits and normalized flag after any slerp overload.
     */
    @Test
    void slerp_whenAnyArguments_doesNotModifyThem() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < SLERP_TIMES; i++) {
            final var q1 = randomQuaternion(randomizer);
            final var q2 = randomQuaternion(randomizer);
            if (i % 2 == 0) {
                q1.normalize();
                q2.normalize();
            }
            // check both signs of the dot product
            for (final var other : new Quaternion[]{q2, negate(q2)}) {
                final var bits1 = rawBits(q1);
                final var bits2 = rawBits(other);
                final var normalized1 = q1.isNormalized();
                final var normalized2 = other.isNormalized();
                final var t = randomizer.nextDouble(0.0, 1.0);

                q1.slerp(other, t, new Quaternion());
                q1.slerpAndReturnNew(other, t);
                Quaternion.slerp(q1, other, t, new Quaternion());
                Quaternion.slerpAndReturnNew(q1, other, t);

                assertArrayEquals(bits1, rawBits(q1));
                assertArrayEquals(bits2, rawBits(other));
                assertEquals(normalized1, q1.isNormalized());
                assertEquals(normalized2, other.isNormalized());
            }
        }
    }

    /**
     * Repeated calls allocate no memory, for any sign of the dot product and for close quaternions.
     */
    @Test
    void slerp_whenCalledRepeatedly_allocatesNoMemory() {
        final var bean = allocationBean();
        final var randomizer = new UniformRandomizer();
        final var q1 = randomQuaternion(randomizer);
        q1.normalize();
        final var q2 = randomQuaternion(randomizer);
        q2.normalize();
        final var negated = negate(q2);
        final var close = rotate4d(q1, SLERP_THRESHOLD_ANGLE / 2.0);
        final var result = new Quaternion();

        for (var i = 0; i < WARM_UP_CALLS; i++) {
            slerpAll(q1, q2, negated, close, (double) i / WARM_UP_CALLS, result);
        }
        final var before = bean.getCurrentThreadAllocatedBytes();
        for (var i = 0; i < MEASURED_CALLS; i++) {
            slerpAll(q1, q2, negated, close, (double) i / MEASURED_CALLS, result);
        }
        final var allocated = bean.getCurrentThreadAllocatedBytes() - before;

        // less than one byte per call, to ignore unrelated allocations of the JVM
        assertTrue(allocated < MEASURED_CALLS, "allocated bytes: " + allocated);
    }

    /**
     * Using an argument as the result instance gives the same values as using a third instance.
     */
    @Test
    void slerp_whenResultIsAnArgument_returnsSameValues() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < SLERP_TIMES; i++) {
            final var q1 = randomQuaternion(randomizer);
            final var q2 = i % 2 == 0 ? randomQuaternion(randomizer) : rotate4d(q1, SLERP_THRESHOLD_ANGLE / 2.0);
            final var t = randomizer.nextDouble(0.0, 1.0);
            final var expected = Quaternion.slerpAndReturnNew(q1, q2, t);

            final var first = new Quaternion(q1);
            Quaternion.slerp(first, q2, t, first);
            final var second = new Quaternion(q2);
            Quaternion.slerp(q1, second, t, second);
            final var same = new Quaternion(q1);
            Quaternion.slerp(same, same, t, same);

            assertArrayEquals(expected.getValues(), first.getValues(), 0.0);
            assertArrayEquals(expected.getValues(), second.getValues(), 0.0);
            assertArrayEquals(Quaternion.slerpAndReturnNew(q1, q1, t).getValues(), same.getValues(), 0.0);
        }
    }

    /**
     * Close quaternions give a unit quaternion lying between both, which changes continuously with t.
     */
    @Test
    void slerp_whenCloseQuaternions_returnsUnitQuaternionBetweenBoth() {
        final var randomizer = new UniformRandomizer();
        final var angles = new double[]{1e-12, 1e-11, 1e-10, 1e-9, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 2e-3,
                1.999 * SLERP_THRESHOLD_ANGLE, 2.001 * SLERP_THRESHOLD_ANGLE};
        for (final var angle : angles) {
            final var q1 = randomQuaternion(randomizer);
            q1.normalize();
            // half the rotation angle is the angle between quaternions as vectors of 4 components
            final var q2 = rotate4d(q1, angle / 2.0);
            final var total = angleBetween(q1, q2);
            assertEquals(angle / 2.0, total, SLERP_ERROR);

            var previous = q1;
            for (var i = 0; i <= SLERP_STEPS; i++) {
                final var result = Quaternion.slerpAndReturnNew(q1, q2, (double) i / SLERP_STEPS);

                assertEquals(1.0, norm(result), SLERP_ERROR);
                assertEquals(total, angleBetween(q1, result) + angleBetween(result, q2), SLERP_ERROR);
                assertTrue(angleBetween(previous, result) <= total / SLERP_STEPS * 1.01 + SLERP_ERROR);
                previous = result;
            }
            assertArrayEquals(q2.getValues(), previous.getValues(), SLERP_ERROR);
        }
    }

    /**
     * Interpolating a quaternion and its opposite gives the same rotation.
     */
    @Test
    void slerp_whenOppositeQuaternions_returnsSameRotation() throws RotationException {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < SLERP_TIMES; i++) {
            final var q = randomQuaternion(randomizer);
            q.normalize();
            final var opposite = negate(q);
            for (final var t : new double[]{0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0}) {
                final var result = Quaternion.slerpAndReturnNew(q, opposite, t);

                assertTrue(result.equals(q, SLERP_ERROR) || result.equals(opposite, SLERP_ERROR));
            }
        }
    }

    /**
     * For unit arguments results are equal to the ones of the formula used previously.
     */
    @Test
    void slerp_whenUnitQuaternions_returnsSameValuesAsPreviousFormula() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < SLERP_TIMES; i++) {
            final var q1 = randomQuaternion(randomizer);
            q1.normalize();
            final var q2 = randomQuaternion(randomizer);
            q2.normalize();
            final var t = randomizer.nextDouble(0.0, 1.0);

            final var result = Quaternion.slerpAndReturnNew(q1, q2, t);

            assertArrayEquals(previousSlerp(q1, q2, t), result.getValues(), SLERP_ERROR);
        }
    }

    /**
     * A dot product equal to negative zero is not negative, hence the 2nd quaternion is not reversed.
     */
    @Test
    void slerp_whenDotProductIsNegativeZero_returnsSecondQuaternionAtTheEnd() {
        final var q1 = new Quaternion(1.0, 0.0, 0.0, 0.0);
        final var q2 = new Quaternion(-0.0, -1.0, -1.0, -1.0);
        q2.normalize();

        final var result = Quaternion.slerpAndReturnNew(q1, q2, 1.0);

        assertArrayEquals(q2.getValues(), result.getValues(), SLERP_ERROR);
    }

    /**
     * The double array overload gives exactly the same values as the quaternion one.
     */
    @Test
    void slerp_whenDoubleArrays_returnsSameValuesAsQuaternions() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < SLERP_TIMES; i++) {
            final var q1 = randomQuaternion(randomizer);
            final var q2 = secondQuaternion(randomizer, q1, i);
            final var t = randomizer.nextDouble(0.0, 1.0);
            final var expected = Quaternion.slerpAndReturnNew(q1, q2, t).getValues();

            final var array1 = doubleArray(q1, OFFSET1);
            final var array2 = doubleArray(q2, OFFSET2);
            final var result = doubleArray(null, 0);
            Quaternion.slerp(array1, OFFSET1, array2, OFFSET2, t, result, RESULT_OFFSET);

            assertArrayEquals(insert(doubleArray(null, 0), expected, RESULT_OFFSET), result, 0.0);
            assertArrayEquals(doubleArray(q1, OFFSET1), array1, 0.0);
            assertArrayEquals(doubleArray(q2, OFFSET2), array2, 0.0);
        }
    }

    /**
     * The float array overload gives the values of the quaternion one rounded to float.
     */
    @Test
    void slerp_whenFloatArrays_returnsSameValuesAsQuaternions() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < SLERP_TIMES; i++) {
            final var original1 = randomQuaternion(randomizer);
            final var original2 = secondQuaternion(randomizer, original1, i);
            final var array1 = toFloat(doubleArray(original1, OFFSET1));
            final var array2 = toFloat(doubleArray(original2, OFFSET2));
            final var t = randomizer.nextDouble(0.0, 1.0);
            // quaternions containing the values once rounded to float
            final var q1 = quaternionAt(array1, OFFSET1);
            final var q2 = quaternionAt(array2, OFFSET2);
            final var expected = insert(doubleArray(null, 0),
                    Quaternion.slerpAndReturnNew(q1, q2, t).getValues(), RESULT_OFFSET);

            final var result = toFloat(doubleArray(null, 0));
            Quaternion.slerp(array1, OFFSET1, array2, OFFSET2, t, result, RESULT_OFFSET);

            assertArrayEquals(toFloat(expected), result, 0.0f);
            assertArrayEquals(toFloat(doubleArray(original1, OFFSET1)), array1, 0.0f);
            assertArrayEquals(toFloat(doubleArray(original2, OFFSET2)), array2, 0.0f);
        }
    }

    /**
     * The result can be stored in the array of the keyframes, even in ranges overlapping them.
     */
    @Test
    void slerp_whenResultArrayIsAnArgument_returnsSameValues() {
        final var randomizer = new UniformRandomizer();
        for (var i = 0; i < SLERP_TIMES; i++) {
            final var source = new double[SLERP_ARRAY_LENGTH];
            for (var j = 0; j < SLERP_ARRAY_LENGTH; j++) {
                source[j] = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            }
            final var floatSource = toFloat(source);
            final var t = randomizer.nextDouble(0.0, 1.0);

            // adjacent and overlapping keyframes
            for (final var offset2 : new int[]{0, 2, Quaternion.N_PARAMS}) {
                final var expected = new double[Quaternion.N_PARAMS];
                Quaternion.slerp(source.clone(), 0, source.clone(), offset2, t, expected, 0);
                final var floatExpected = new float[Quaternion.N_PARAMS];
                Quaternion.slerp(floatSource.clone(), 0, floatSource.clone(), offset2, t, floatExpected, 0);

                for (var offset = 0; offset <= SLERP_ARRAY_LENGTH - Quaternion.N_PARAMS; offset++) {
                    final var array = source.clone();
                    Quaternion.slerp(array, 0, array, offset2, t, array, offset);
                    final var floatArray = floatSource.clone();
                    Quaternion.slerp(floatArray, 0, floatArray, offset2, t, floatArray, offset);

                    assertArrayEquals(insert(source.clone(), expected, offset), array, 0.0);
                    final var floatResult = floatSource.clone();
                    System.arraycopy(floatExpected, 0, floatResult, offset, Quaternion.N_PARAMS);
                    assertArrayEquals(floatResult, floatArray, 0.0f);
                }
            }
        }
    }

    /**
     * Repeated calls on arrays allocate no memory.
     */
    @Test
    void slerp_whenArraysCalledRepeatedly_allocatesNoMemory() {
        final var bean = allocationBean();
        final var randomizer = new UniformRandomizer();
        final var q1 = randomQuaternion(randomizer);
        q1.normalize();
        final var q2 = randomQuaternion(randomizer);
        q2.normalize();
        final var keyframes = new double[ALLOCATION_KEYFRAMES * Quaternion.N_PARAMS];
        insert(keyframes, q1.getValues(), 0);
        insert(keyframes, q2.getValues(), Quaternion.N_PARAMS);
        insert(keyframes, negate(q2).getValues(), 2 * Quaternion.N_PARAMS);
        insert(keyframes, rotate4d(q1, SLERP_THRESHOLD_ANGLE / 2.0).getValues(), 3 * Quaternion.N_PARAMS);
        final var floatKeyframes = toFloat(keyframes);
        final var result = new double[Quaternion.N_PARAMS];
        final var floatResult = new float[Quaternion.N_PARAMS];

        for (var i = 0; i < WARM_UP_CALLS; i++) {
            slerpAll(keyframes, floatKeyframes, (double) i / WARM_UP_CALLS, result, floatResult);
        }
        final var before = bean.getCurrentThreadAllocatedBytes();
        for (var i = 0; i < MEASURED_CALLS; i++) {
            slerpAll(keyframes, floatKeyframes, (double) i / MEASURED_CALLS, result, floatResult);
        }
        final var allocated = bean.getCurrentThreadAllocatedBytes() - before;

        // less than one byte per call, to ignore unrelated allocations of the JVM
        assertTrue(allocated < MEASURED_CALLS, "allocated bytes: " + allocated);
    }

    /**
     * An invalid interpolation ratio or offset throws and leaves the result of the double overload unmodified.
     */
    @Test
    void slerp_whenInvalidDoubleArrayArguments_throwsIllegalArgumentException() {
        final var q = new double[SLERP_ARRAY_LENGTH];
        final var shortArray = new double[Quaternion.N_PARAMS - 1];
        final var result = doubleArray(null, 0);

        for (final var t : new double[]{-0.1, 1.1}) {
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.slerp(q, 0, q, 0, t, result, 0));
        }
        for (final var offset : invalidOffsets()) {
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.slerp(q, offset, q, 0, 0.5, result, 0));
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.slerp(q, 0, q, offset, 0.5, result, 0));
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.slerp(q, 0, q, 0, 0.5, result, offset));
        }
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.slerp(shortArray, 0, q, 0, 0.5, result, 0));
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.slerp(q, 0, shortArray, 0, 0.5, result, 0));
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.slerp(q, 0, q, 0, 0.5, shortArray, 0));

        assertArrayEquals(doubleArray(null, 0), result, 0.0);
        assertArrayEquals(new double[Quaternion.N_PARAMS - 1], shortArray, 0.0);
    }

    /**
     * An invalid interpolation ratio or offset throws and leaves the result of the float overload unmodified.
     */
    @Test
    void slerp_whenInvalidFloatArrayArguments_throwsIllegalArgumentException() {
        final var q = new float[SLERP_ARRAY_LENGTH];
        final var shortArray = new float[Quaternion.N_PARAMS - 1];
        final var result = toFloat(doubleArray(null, 0));

        for (final var t : new double[]{-0.1, 1.1}) {
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.slerp(q, 0, q, 0, t, result, 0));
        }
        for (final var offset : invalidOffsets()) {
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.slerp(q, offset, q, 0, 0.5, result, 0));
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.slerp(q, 0, q, offset, 0.5, result, 0));
            assertThrows(IllegalArgumentException.class,
                    () -> Quaternion.slerp(q, 0, q, 0, 0.5, result, offset));
        }
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.slerp(shortArray, 0, q, 0, 0.5, result, 0));
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.slerp(q, 0, shortArray, 0, 0.5, result, 0));
        assertThrows(IllegalArgumentException.class,
                () -> Quaternion.slerp(q, 0, q, 0, 0.5, shortArray, 0));

        assertArrayEquals(toFloat(doubleArray(null, 0)), result, 0.0f);
        assertArrayEquals(new float[Quaternion.N_PARAMS - 1], shortArray, 0.0f);
    }

    /**
     * Gets the bean measuring allocated memory, skipping the test if it is not supported.
     *
     * @return the bean.
     */
    private static ThreadMXBean allocationBean() {
        final var bean = ManagementFactory.getThreadMXBean();
        assumeTrue(bean instanceof ThreadMXBean);
        final var result = (ThreadMXBean) bean;
        assumeTrue(result.isThreadAllocatedMemorySupported() && result.isThreadAllocatedMemoryEnabled());
        return result;
    }

    /**
     * Interpolates a quaternion with a distant, an opposite and a close one.
     *
     * @param q1      1st quaternion.
     * @param q2      distant quaternion.
     * @param negated opposite of the distant quaternion.
     * @param close   close quaternion.
     * @param t       interpolation ratio.
     * @param result  instance where results are stored.
     */
    private static void slerpAll(final Quaternion q1, final Quaternion q2, final Quaternion negated,
                                 final Quaternion close, final double t, final Quaternion result) {
        Quaternion.slerp(q1, q2, t, result);
        Quaternion.slerp(q1, negated, t, result);
        Quaternion.slerp(q1, close, t, result);
    }

    /**
     * Creates a random quaternion which is not normalized.
     *
     * @param randomizer a randomizer.
     * @return a new quaternion.
     */
    private static Quaternion randomQuaternion(final UniformRandomizer randomizer) {
        return new Quaternion(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
    }

    /**
     * Creates the opposite of a quaternion, which represents the same rotation.
     *
     * @param q a quaternion.
     * @return a new quaternion.
     */
    private static Quaternion negate(final Quaternion q) {
        return new Quaternion(-q.getA(), -q.getB(), -q.getC(), -q.getD());
    }

    /**
     * Creates a quaternion forming the provided angle with a quaternion, as vectors of 4 components.
     *
     * @param q     a quaternion.
     * @param angle angle in radians.
     * @return a new quaternion having the same norm as q.
     */
    private static Quaternion rotate4d(final Quaternion q, final double angle) {
        final var cos = Math.cos(angle);
        final var sin = Math.sin(angle);
        // (-b, a, -d, c) is orthogonal to (a, b, c, d) and has the same norm
        return new Quaternion(cos * q.getA() - sin * q.getB(), cos * q.getB() + sin * q.getA(),
                cos * q.getC() - sin * q.getD(), cos * q.getD() + sin * q.getC());
    }

    /**
     * Computes the norm of a quaternion.
     *
     * @param q a quaternion.
     * @return the norm.
     */
    private static double norm(final Quaternion q) {
        return Math.sqrt(q.getA() * q.getA() + q.getB() * q.getB() + q.getC() * q.getC() + q.getD() * q.getD());
    }

    /**
     * Computes the angle between two unit quaternions from the length of their chord, which is accurate for
     * small angles.
     *
     * @param q1 1st unit quaternion.
     * @param q2 2nd unit quaternion.
     * @return the angle in radians.
     */
    private static double angleBetween(final Quaternion q1, final Quaternion q2) {
        final var difference = new Quaternion(q1.getA() - q2.getA(), q1.getB() - q2.getB(),
                q1.getC() - q2.getC(), q1.getD() - q2.getD());
        return 2.0 * Math.asin(norm(difference) / 2.0);
    }

    /**
     * Gets the bits of the values of a quaternion.
     *
     * @param q a quaternion.
     * @return the bits of each value.
     */
    private static long[] rawBits(final Quaternion q) {
        return new long[]{Double.doubleToRawLongBits(q.getA()), Double.doubleToRawLongBits(q.getB()),
                Double.doubleToRawLongBits(q.getC()), Double.doubleToRawLongBits(q.getD())};
    }

    /**
     * Interpolates two unit quaternions with the formula used before slerp was rewritten.
     *
     * @param q1 1st unit quaternion.
     * @param q2 2nd unit quaternion.
     * @param t  interpolation ratio.
     * @return the interpolated values.
     */
    private static double[] previousSlerp(final Quaternion q1, final Quaternion q2, final double t) {
        final var v1 = q1.getValues();
        final var v2 = q2.getValues();
        var dot = v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2] + v1[3] * v2[3];
        final var sign = dot < 0.0 ? -1.0 : 1.0;
        dot = Math.abs(dot);

        final var theta0 = Math.acos(dot);
        final var theta = theta0 * t;
        final var s2 = Math.sin(theta) / Math.sin(theta0);
        final var s1 = Math.cos(theta) - dot * s2;

        final var result = new double[Quaternion.N_PARAMS];
        for (var i = 0; i < Quaternion.N_PARAMS; i++) {
            result[i] = s1 * v1[i] + s2 * sign * v2[i];
        }
        return result;
    }

    /**
     * Gets offsets which are not valid for arrays of {@value #SLERP_ARRAY_LENGTH} values.
     *
     * @return the offsets.
     */
    private static int[] invalidOffsets() {
        return new int[]{Integer.MIN_VALUE, -1, SLERP_ARRAY_LENGTH - Quaternion.N_PARAMS + 1, Integer.MAX_VALUE};
    }

    /**
     * Creates the 2nd quaternion of a test case, alternating distant ones having both signs of the dot product,
     * close ones and unit ones.
     *
     * @param randomizer a randomizer.
     * @param q1         1st quaternion, which is normalized in some cases.
     * @param index      index of the test case.
     * @return the 2nd quaternion.
     */
    private static Quaternion secondQuaternion(final UniformRandomizer randomizer, final Quaternion q1,
                                               final int index) {
        final var q2 = randomQuaternion(randomizer);
        return switch (index % 4) {
            case 0 -> q2;
            case 1 -> negate(q2);
            case 2 -> rotate4d(q1, SLERP_THRESHOLD_ANGLE / 2.0);
            default -> {
                q1.normalize();
                q2.normalize();
                yield q2;
            }
        };
    }

    /**
     * Creates an array filled with {@value #UNTOUCHED}, optionally containing a quaternion.
     *
     * @param q      quaternion to be stored, or null.
     * @param offset position where the quaternion is stored.
     * @return a new array.
     */
    private static double[] doubleArray(final Quaternion q, final int offset) {
        final var result = new double[SLERP_ARRAY_LENGTH];
        Arrays.fill(result, UNTOUCHED);
        if (q != null) {
            insert(result, q.getValues(), offset);
        }
        return result;
    }

    /**
     * Copies values into an array.
     *
     * @param array  destination array.
     * @param values values to be copied.
     * @param offset position where values are copied.
     * @return the destination array.
     */
    private static double[] insert(final double[] array, final double[] values, final int offset) {
        System.arraycopy(values, 0, array, offset, values.length);
        return array;
    }

    /**
     * Rounds values to float.
     *
     * @param values values to be rounded.
     * @return a new array.
     */
    private static float[] toFloat(final double[] values) {
        final var result = new float[values.length];
        for (var i = 0; i < values.length; i++) {
            result[i] = (float) values[i];
        }
        return result;
    }

    /**
     * Creates a quaternion from the values stored in an array.
     *
     * @param array  array containing the values.
     * @param offset position of the quaternion.
     * @return a new quaternion.
     */
    private static Quaternion quaternionAt(final float[] array, final int offset) {
        return new Quaternion(array[offset], array[offset + 1], array[offset + 2], array[offset + 3]);
    }

    /**
     * Interpolates on arrays a quaternion with a distant, an opposite and a close one.
     *
     * @param keyframes      the four quaternions stored consecutively.
     * @param floatKeyframes the same quaternions as floats.
     * @param t              interpolation ratio.
     * @param result         array where results are stored.
     * @param floatResult    array where float results are stored.
     */
    private static void slerpAll(final double[] keyframes, final float[] floatKeyframes, final double t,
                                 final double[] result, final float[] floatResult) {
        for (var i = 1; i < ALLOCATION_KEYFRAMES; i++) {
            final var offset = i * Quaternion.N_PARAMS;
            Quaternion.slerp(keyframes, 0, keyframes, offset, t, result, 0);
            Quaternion.slerp(floatKeyframes, 0, floatKeyframes, offset, t, floatResult, 0);
        }
    }

    /**
     * Creates a random unit vector.
     *
     * @param randomizer randomizer to generate values.
     * @return a new vector of length 3 and unit norm.
     */
    private static double[] randomDirection(final UniformRandomizer randomizer) {
        final var direction = new double[Quaternion.N_ANGLES];
        randomizer.fill(direction, -1.0, 1.0);
        ArrayUtils.multiplyByScalar(direction, 1.0 / com.irurueta.algebra.Utils.normF(direction), direction);
        return direction;
    }

    /**
     * Returns the rotation angles used to check the left Jacobian.
     *
     * @param randomizer randomizer to generate values.
     * @return the fixed angles followed by a random one up to 2 pi.
     */
    private static double[] leftJacobianAngles(final UniformRandomizer randomizer) {
        final var angles = Arrays.copyOf(LEFT_JACOBIAN_ANGLES, LEFT_JACOBIAN_ANGLES.length + 1);
        angles[LEFT_JACOBIAN_ANGLES.length] = randomizer.nextDouble(0.0, 2.0 * Math.PI);
        return angles;
    }

    /**
     * Computes the exponential map of SO(3), accurate for any angle.
     *
     * @param rotationVector rotation vector.
     * @return the rotation matrix, which is the identity for a null vector.
     * @throws AlgebraException if the matrix cannot be created.
     */
    private static Matrix exp(final double[] rotationVector) throws AlgebraException {
        final var angle = com.irurueta.algebra.Utils.normF(rotationVector);
        if (angle == 0.0) {
            return Matrix.identity(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        }
        final var axis = ArrayUtils.multiplyByScalarAndReturnNew(rotationVector, 1.0 / angle);
        final var result = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        new AxisRotation3D(axis, angle).asInhomogeneousMatrix(result);
        return result;
    }

    /**
     * Computes the left Jacobian by central differences. Its column i is the vector of the skew symmetric part of
     * {@code (exp(d + h e_i) exp(d)' - exp(d - h e_i) exp(d)') / (2 h)}.
     *
     * @param rotationVector rotation vector {@code d}.
     * @return the numerical Jacobian.
     * @throws AlgebraException if matrices cannot be operated.
     */
    private static Matrix numericalLeftJacobian(final double[] rotationVector) throws AlgebraException {
        final var transposed = exp(rotationVector).transposeAndReturnNew();
        final var result = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        for (var i = 0; i < Quaternion.N_ANGLES; i++) {
            final var plus = Arrays.copyOf(rotationVector, rotationVector.length);
            plus[i] += LEFT_JACOBIAN_STEP;
            final var minus = Arrays.copyOf(rotationVector, rotationVector.length);
            minus[i] -= LEFT_JACOBIAN_STEP;

            final var difference = exp(plus);
            difference.subtract(exp(minus));
            difference.multiply(transposed);
            difference.multiplyByScalar(0.5 / LEFT_JACOBIAN_STEP);

            result.setElementAt(0, i, 0.5 * (difference.getElementAt(2, 1) - difference.getElementAt(1, 2)));
            result.setElementAt(1, i, 0.5 * (difference.getElementAt(0, 2) - difference.getElementAt(2, 0)));
            result.setElementAt(2, i, 0.5 * (difference.getElementAt(1, 0) - difference.getElementAt(0, 1)));
        }
        return result;
    }

    /**
     * Checks that {@code J(d) = exp(d) J(-d)}, {@code J(-d) = J(d)'} and {@code J(d) d = d}.
     *
     * @param rotationVector rotation vector {@code d}.
     * @throws AlgebraException if matrices cannot be operated.
     */
    private static void assertLeftJacobianIdentities(final double[] rotationVector) throws AlgebraException {
        final var jacobian = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        Quaternion.rotationVectorToLeftJacobian(rotationVector, jacobian);
        final var opposite = ArrayUtils.multiplyByScalarAndReturnNew(rotationVector, -1.0);
        final var oppositeJacobian = new Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES);
        Quaternion.rotationVectorToLeftJacobian(opposite, oppositeJacobian);

        final var rotated = exp(rotationVector).multiplyAndReturnNew(oppositeJacobian);
        assertTrue(jacobian.equals(rotated, LEFT_JACOBIAN_IDENTITY_ERROR));
        assertTrue(oppositeJacobian.equals(jacobian.transposeAndReturnNew(), LEFT_JACOBIAN_IDENTITY_ERROR));
        final var product = jacobian.multiplyAndReturnNew(Matrix.newFromArray(rotationVector)).toArray();
        assertArrayEquals(rotationVector, product, LEFT_JACOBIAN_IDENTITY_ERROR);
    }
}
