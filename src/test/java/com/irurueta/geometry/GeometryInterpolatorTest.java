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
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.DivisionDistortion;
import com.irurueta.geometry.distortion.FieldOfViewDistortion;
import com.irurueta.geometry.distortion.InverseDistortion;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.sun.management.ThreadMXBean;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.lang.management.ManagementFactory;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Tests for {@link GeometryInterpolator}.
 */
class GeometryInterpolatorTest {

    /**
     * Tolerance for computed values.
     */
    private static final double ERROR = 1e-12;

    /**
     * Tolerance for values computed with float precision.
     */
    private static final float FLOAT_ERROR = 1e-6f;

    /**
     * Interpolation factor halfway between both values.
     */
    private static final double HALF = 0.5;

    /**
     * Rotation angle of the first rotation, in radians.
     */
    private static final double THETA_A = 0.3;

    /**
     * Rotation angle of the second rotation, in radians.
     */
    private static final double THETA_B = 1.7;

    /**
     * Tolerance for camera matrices and decomposed parameters.
     */
    private static final double CAMERA_ERROR = 1e-8;

    /**
     * Tolerance for camera matrices of distorted cameras.
     */
    private static final double DISTORTED_CAMERA_ERROR = 1e-9;

    /**
     * Calls run before measuring allocations.
     */
    private static final int WARM_UP_CALLS = 20_000;

    /**
     * Calls whose allocations are measured.
     */
    private static final int MEASURED_CALLS = 10_000;

    /**
     * Factors 0, 0.5 and 1 give the first point, the middle one and the second one, for any class of 2D point.
     */
    @Test
    void interpolate_when2DPointsAreMixed_givesEndsAndMiddle() {
        final Point2D a = new InhomogeneousPoint2D(1.0, 2.0);
        final Point2D b = new HomogeneousPoint2D(10.0, -4.0, 2.0);
        final Point2D result = new HomogeneousPoint2D();

        GeometryInterpolator.interpolate(a, b, 0.0, result);
        assertPoint(1.0, 2.0, result);

        GeometryInterpolator.interpolate(a, b, 1.0, result);
        assertPoint(5.0, -2.0, result);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertPoint(3.0, 0.0, result);

        assertPoint(1.0, 2.0, a);
        assertPoint(5.0, -2.0, b);
        assertEquals(2.0, ((HomogeneousPoint2D) b).getW());
    }

    /**
     * Factors 0, 0.5 and 1 give the first point, the middle one and the second one, for any class of 3D point.
     */
    @Test
    void interpolate_when3DPointsAreMixed_givesEndsAndMiddle() {
        final Point3D a = new HomogeneousPoint3D(2.0, 4.0, 6.0, 2.0);
        final Point3D b = new InhomogeneousPoint3D(5.0, -2.0, 7.0);
        final Point3D result = new InhomogeneousPoint3D();

        GeometryInterpolator.interpolate(a, b, 0.0, result);
        assertPoint(1.0, 2.0, 3.0, result);

        GeometryInterpolator.interpolate(a, b, 1.0, result);
        assertPoint(5.0, -2.0, 7.0, result);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertPoint(3.0, 0.0, 5.0, result);

        assertPoint(1.0, 2.0, 3.0, a);
        assertPoint(5.0, -2.0, 7.0, b);
    }

    /**
     * The result of a point interpolation can be one of the arguments.
     */
    @Test
    void interpolate_whenPointResultIsAnArgument_givesMiddle() {
        final var a2 = new InhomogeneousPoint2D(1.0, 2.0);
        final var b2 = new InhomogeneousPoint2D(3.0, 4.0);
        final var a3 = new HomogeneousPoint3D(1.0, 2.0, 3.0, 1.0);
        final var b3 = new HomogeneousPoint3D(3.0, 4.0, 5.0, 1.0);

        GeometryInterpolator.interpolate(a2, b2, HALF, a2);
        GeometryInterpolator.interpolate(a3, b3, HALF, b3);

        assertPoint(2.0, 3.0, a2);
        assertPoint(2.0, 3.0, 4.0, b3);
        assertPoint(1.0, 2.0, 3.0, a3);
    }

    /**
     * Points at infinity or with non-finite coordinates are rejected, without modifying the result.
     */
    @Test
    void interpolate_whenPointIsAtInfinity_throwsIllegalArgumentException() {
        final Point2D finite2 = new InhomogeneousPoint2D(1.0, 2.0);
        final Point2D infinite2 = new HomogeneousPoint2D(1.0, 1.0, 0.0);
        final Point2D nan2 = new InhomogeneousPoint2D(Double.NaN, 1.0);
        final Point2D nanWeight2 = new HomogeneousPoint2D(1.0, 1.0, Double.NaN);
        final Point3D finite3 = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final Point3D infinite3 = new HomogeneousPoint3D(1.0, 1.0, 1.0, 0.0);
        final Point3D nan3 = new HomogeneousPoint3D(1.0, 1.0, 1.0, Double.NaN);
        final var result2 = new InhomogeneousPoint2D(7.0, 8.0);
        final var result3 = new InhomogeneousPoint3D(7.0, 8.0, 9.0);

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(infinite2, finite2, HALF, result2));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(finite2, nan2, HALF, result2));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(finite2, nanWeight2, HALF, result2));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(infinite3, finite3, HALF, result3));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(finite3, nan3, HALF, result3));

        assertPoint(7.0, 8.0, result2);
        assertPoint(7.0, 8.0, 9.0, result3);
    }

    /**
     * Factors out of range are rejected by every kind of value, without modifying the result.
     *
     * @param t invalid factor.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-0.1, 1.1, Double.NaN, Double.POSITIVE_INFINITY})
    void interpolate_whenFactorIsInvalid_throwsIllegalArgumentException(final double t) {
        final var point2 = new InhomogeneousPoint2D(1.0, 2.0);
        final var point3 = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var vector = new double[]{1.0};
        final var floatVector = new float[]{1.0f};
        final var quaternion = new Quaternion();
        final var euclidean = new EuclideanTransformation3D();
        final var metric = new MetricTransformation3D();

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(point2, point2, t, point2));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(point3, point3, t, point3));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(vector, vector, t, vector));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(vector, 0, vector, 0, 1, t, vector, 0));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(floatVector, floatVector, t, floatVector));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(floatVector, 0, floatVector, 0, 1, t, floatVector, 0));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(quaternion, quaternion, t, quaternion));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(euclidean, euclidean, t, euclidean));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(metric, metric, t, metric));

        assertPoint(1.0, 2.0, point2);
        assertArrayEquals(new double[]{1.0}, vector);
        assertArrayEquals(new float[]{1.0f}, floatVector);
        assertEquals(1.0, metric.getScale());
    }

    /**
     * Vectors are interpolated component by component, being exact at both ends.
     */
    @Test
    void interpolate_whenDoubleVectors_givesEndsAndMiddle() {
        final var a = new double[]{0.1, 2.0, -3.0};
        final var b = new double[]{0.7, 4.0, 3.0};
        final var result = new double[3];

        GeometryInterpolator.interpolate(a, b, 0.0, result);
        assertArrayEquals(a, result);

        GeometryInterpolator.interpolate(a, b, 1.0, result);
        assertArrayEquals(b, result);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertArrayEquals(new double[]{0.4, 3.0, 0.0}, result, ERROR);
        assertArrayEquals(new double[]{0.1, 2.0, -3.0}, a);
        assertArrayEquals(new double[]{0.7, 4.0, 3.0}, b);

        GeometryInterpolator.interpolate(a, b, HALF, b);
        assertArrayEquals(new double[]{0.4, 3.0, 0.0}, b, ERROR);
    }

    /**
     * Float vectors are interpolated component by component.
     */
    @Test
    void interpolate_whenFloatVectors_givesEndsAndMiddle() {
        final var a = new float[]{0.1f, 2.0f};
        final var b = new float[]{0.7f, 4.0f};
        final var result = new float[2];

        GeometryInterpolator.interpolate(a, b, 0.0, result);
        assertArrayEquals(a, result);

        GeometryInterpolator.interpolate(a, b, 1.0, result);
        assertArrayEquals(b, result);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertArrayEquals(new float[]{0.4f, 3.0f}, result, FLOAT_ERROR);

        GeometryInterpolator.interpolate(a, b, HALF, a);
        assertArrayEquals(new float[]{0.4f, 3.0f}, a, FLOAT_ERROR);
    }

    /**
     * Ranges of arrays are interpolated without writing outside the result range, which can be an argument range.
     */
    @Test
    void interpolate_whenRanges_writesOnlyResultRange() {
        final var a = new double[]{-1.0, 1.0, 2.0};
        final var b = new double[]{3.0, 4.0, -1.0};
        final var result = new double[]{9.0, 9.0, 9.0, 9.0};
        final var floatA = new float[]{-1.0f, 1.0f, 2.0f};
        final var floatB = new float[]{3.0f, 4.0f, -1.0f};
        final var floatResult = new float[]{9.0f, 9.0f, 9.0f, 9.0f};

        GeometryInterpolator.interpolate(a, 1, b, 0, 2, HALF, result, 1);
        GeometryInterpolator.interpolate(floatA, 1, floatB, 0, 2, HALF, floatResult, 1);
        assertArrayEquals(new double[]{9.0, 2.0, 3.0, 9.0}, result);
        assertArrayEquals(new float[]{9.0f, 2.0f, 3.0f, 9.0f}, floatResult);

        GeometryInterpolator.interpolate(a, 1, b, 0, 2, HALF, a, 1);
        GeometryInterpolator.interpolate(floatA, 1, floatB, 0, 2, HALF, floatB, 0);
        assertArrayEquals(new double[]{-1.0, 2.0, 3.0}, a);
        assertArrayEquals(new float[]{2.0f, 3.0f, -1.0f}, floatB);

        // ranges of one array that do not overlap
        final var shared = new double[]{1.0, 3.0, 0.0};
        GeometryInterpolator.interpolate(shared, 0, shared, 1, 1, HALF, shared, 2);
        assertArrayEquals(new double[]{1.0, 3.0, 2.0}, shared);
    }

    /**
     * An empty range is valid and writes nothing.
     */
    @Test
    void interpolate_whenCountIsZero_writesNothing() {
        final var a = new double[]{1.0};
        final var result = new double[]{9.0};

        GeometryInterpolator.interpolate(a, 1, a, 0, 0, HALF, result, 1);

        assertArrayEquals(new double[]{9.0}, result);
    }

    /**
     * Arrays of different lengths are rejected, without modifying the result.
     */
    @Test
    void interpolate_whenLengthsDiffer_throwsIllegalArgumentException() {
        final var two = new double[]{1.0, 2.0};
        final var one = new double[]{3.0};
        final var floatTwo = new float[]{1.0f, 2.0f};
        final var floatOne = new float[]{3.0f};

        assertThrows(IllegalArgumentException.class, () -> GeometryInterpolator.interpolate(one, two, HALF, two));
        assertThrows(IllegalArgumentException.class, () -> GeometryInterpolator.interpolate(two, one, HALF, two));
        assertThrows(IllegalArgumentException.class, () -> GeometryInterpolator.interpolate(two, two, HALF, one));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(floatOne, floatTwo, HALF, floatTwo));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(floatTwo, floatOne, HALF, floatTwo));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(floatTwo, floatTwo, HALF, floatOne));

        assertArrayEquals(new double[]{1.0, 2.0}, two);
        assertArrayEquals(new double[]{3.0}, one);
        assertArrayEquals(new float[]{1.0f, 2.0f}, floatTwo);
    }

    /**
     * Invalid offsets and counts are rejected, without modifying the result.
     *
     * @param values offset of a, offset of b, count and offset of the result.
     */
    @ParameterizedTest
    @ValueSource(strings = {"-1,0,1,0", "0,-1,1,0", "0,0,1,-1", "0,0,-1,0", "3,0,1,0", "0,3,1,0", "0,0,1,3",
            "0,0,4,0", "2,0,2,0", "0,2147483647,2,0"})
    void interpolate_whenRangeIsInvalid_throwsIllegalArgumentException(final String values) {
        final var parts = values.split(",");
        final var aOffset = Integer.parseInt(parts[0]);
        final var bOffset = Integer.parseInt(parts[1]);
        final var count = Integer.parseInt(parts[2]);
        final var resultOffset = Integer.parseInt(parts[3]);
        final var a = new double[]{1.0, 2.0, 3.0};
        final var result = new double[]{9.0, 9.0, 9.0};
        final var floatA = new float[]{1.0f, 2.0f, 3.0f};
        final var floatResult = new float[]{9.0f, 9.0f, 9.0f};

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(a, aOffset, a, bOffset, count, HALF, result, resultOffset));
        assertThrows(IllegalArgumentException.class, () -> GeometryInterpolator.interpolate(floatA, aOffset, floatA,
                bOffset, count, HALF, floatResult, resultOffset));

        assertArrayEquals(new double[]{9.0, 9.0, 9.0}, result);
        assertArrayEquals(new float[]{9.0f, 9.0f, 9.0f}, floatResult);
    }

    /**
     * A result range that partially overlaps an argument range is rejected.
     */
    @Test
    void interpolate_whenResultPartiallyOverlapsArgument_throwsIllegalArgumentException() {
        final var shared = new double[]{1.0, 2.0, 3.0};
        final var other = new double[]{4.0, 5.0, 6.0};
        final var floatShared = new float[]{1.0f, 2.0f, 3.0f};
        final var floatOther = new float[]{4.0f, 5.0f, 6.0f};

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(shared, 0, other, 0, 2, HALF, shared, 1));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(other, 0, shared, 1, 2, HALF, shared, 0));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(floatShared, 0, floatOther, 0, 2, HALF, floatShared, 1));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(floatOther, 0, floatShared, 1, 2, HALF, floatShared, 0));

        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, shared);
        assertArrayEquals(new float[]{1.0f, 2.0f, 3.0f}, floatShared);
    }

    /**
     * Factors 0 and 1 give the rotations of the arguments, and 0.5 a rotation at the same angle of both.
     */
    @Test
    void interpolate_whenQuaternions_givesEndsAndHalfAngle() {
        final var a = new Quaternion(axisA(), THETA_A);
        final var b = new Quaternion(axisB(), THETA_B);
        final var result = new Quaternion();

        GeometryInterpolator.interpolate(a, b, 0.0, result);
        assertSameRotation(a, result);

        GeometryInterpolator.interpolate(a, b, 1.0, result);
        assertSameRotation(b, result);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        final var total = angle(a, b);
        assertEquals(total * HALF, angle(a, result), ERROR);
        assertEquals(total * HALF, angle(b, result), ERROR);
        assertArrayEquals(new Quaternion(axisA(), THETA_A).getValues(), a.getValues());
        assertArrayEquals(new Quaternion(axisB(), THETA_B).getValues(), b.getValues());

        final var expected = new Quaternion(result);
        GeometryInterpolator.interpolate(a, b, HALF, a);
        assertSameRotation(expected, a);
    }

    /**
     * A quaternion and its negation are the same rotation, so there is no turn between them.
     */
    @Test
    void interpolate_whenQuaternionsAreOpposite_doesNotTurn() {
        final var a = new Quaternion(axisA(), THETA_A);
        final var b = new Quaternion(-a.getA(), -a.getB(), -a.getC(), -a.getD());
        final var result = new Quaternion();

        GeometryInterpolator.interpolate(a, b, HALF, result);

        assertSameRotation(a, result);
    }

    /**
     * Quaternions without a finite norm greater than zero are rejected, without modifying the result.
     *
     * @param value value of the real part of the invalid quaternion.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, Double.NaN, Double.POSITIVE_INFINITY, 1e200})
    void interpolate_whenQuaternionNormIsInvalid_throwsIllegalArgumentException(final double value) {
        final var invalid = new Quaternion(value, 0.0, 0.0, 0.0);
        final var valid = new Quaternion(axisA(), THETA_A);
        final var result = new Quaternion();
        final var values = result.getValues();

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(invalid, valid, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));

        assertArrayEquals(values, result.getValues());
    }

    /**
     * Euclidean transformations with any class of rotation are interpolated, without modifying the arguments.
     *
     * @param type class of rotation.
     */
    @ParameterizedTest
    @EnumSource(Rotation3DType.class)
    void interpolate_whenEuclideanTransformations_givesEndsAndMiddle(final Rotation3DType type) {
        final var rotationA = rotation(type, axisA(), THETA_A);
        final var rotationB = rotation(type, axisB(), THETA_B);
        final var a = new EuclideanTransformation3D(rotationA, new double[]{1.0, 2.0, 3.0});
        final var b = new EuclideanTransformation3D(rotationB, new double[]{5.0, -2.0, 7.0});
        final var result = new EuclideanTransformation3D();
        final var expectedA = new Quaternion(axisA(), THETA_A);
        final var expectedB = new Quaternion(axisB(), THETA_B);

        GeometryInterpolator.interpolate(a, b, 0.0, result);
        assertArrayEquals(a.getTranslation(), result.getTranslation());
        assertSameRotation(expectedA, (Quaternion) result.getRotation());

        GeometryInterpolator.interpolate(a, b, 1.0, result);
        assertArrayEquals(b.getTranslation(), result.getTranslation());
        assertSameRotation(expectedB, (Quaternion) result.getRotation());

        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertArrayEquals(new double[]{3.0, 0.0, 5.0}, result.getTranslation(), ERROR);
        final var rotation = (Quaternion) result.getRotation();
        assertEquals(angle(expectedA, expectedB) * HALF, angle(expectedA, rotation), ERROR);
        assertEquals(angle(expectedA, expectedB) * HALF, angle(expectedB, rotation), ERROR);

        assertSame(rotationA, a.getRotation());
        assertSame(rotationB, b.getRotation());
        assertSameRotation(expectedA, a.getRotation().toQuaternion());
        assertSameRotation(expectedB, b.getRotation().toQuaternion());
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, a.getTranslation());
        assertArrayEquals(new double[]{5.0, -2.0, 7.0}, b.getTranslation());
    }

    /**
     * Metric transformations also interpolate the scale.
     */
    @Test
    void interpolate_whenMetricTransformations_interpolatesScale() {
        final var a = new MetricTransformation3D(new Quaternion(axisA(), THETA_A), new double[]{1.0, 2.0, 3.0}, 2.0);
        final var b = new MetricTransformation3D(new Quaternion(axisB(), THETA_B), new double[]{3.0, 4.0, 5.0}, 4.0);
        final var result = new MetricTransformation3D();

        GeometryInterpolator.interpolate(a, b, 0.0, result);
        assertEquals(2.0, result.getScale());
        GeometryInterpolator.interpolate(a, b, 1.0, result);
        assertEquals(4.0, result.getScale());
        GeometryInterpolator.interpolate(a, b, HALF, result);

        assertEquals(3.0, result.getScale(), ERROR);
        assertArrayEquals(new double[]{2.0, 3.0, 4.0}, result.getTranslation(), ERROR);
        assertEquals(2.0, a.getScale());
        assertEquals(4.0, b.getScale());
    }

    /**
     * The result rotation is written in place when it is its own quaternion, and replaced only once otherwise.
     *
     * @param type class of the rotation that the result has before interpolating.
     */
    @ParameterizedTest
    @EnumSource(Rotation3DType.class)
    void interpolate_whenResultHasOwnRotation_setsQuaternionOnce(final Rotation3DType type) {
        final var a = transformation(axisA(), THETA_A);
        final var b = transformation(axisB(), THETA_B);
        final var initial = rotation(type, axisB(), THETA_A);
        final var result = new EuclideanTransformation3D(initial);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        final var first = result.getRotation();
        GeometryInterpolator.interpolate(a, b, HALF, result);

        assertSame(first, result.getRotation());
        assertEquals(Rotation3DType.QUATERNION, first.getType());
        assertEquals(type == Rotation3DType.QUATERNION, initial == first);
    }

    /**
     * A rotation instance shared by an argument and the result is not modified.
     */
    @Test
    void interpolate_whenResultSharesRotationWithArgument_doesNotModifyArgument() {
        final var sharedA = new Quaternion(axisA(), THETA_A);
        final var sharedB = new Quaternion(axisB(), THETA_B);
        final var a = new EuclideanTransformation3D(sharedA);
        final var b = new EuclideanTransformation3D(sharedB);
        final var resultSharingA = new EuclideanTransformation3D(sharedA);
        final var resultSharingB = new EuclideanTransformation3D(sharedB);

        GeometryInterpolator.interpolate(a, b, HALF, resultSharingA);
        GeometryInterpolator.interpolate(a, b, HALF, resultSharingB);

        assertNotSame(sharedA, resultSharingA.getRotation());
        assertNotSame(sharedB, resultSharingB.getRotation());
        assertArrayEquals(new Quaternion(axisA(), THETA_A).getValues(), sharedA.getValues());
        assertArrayEquals(new Quaternion(axisB(), THETA_B).getValues(), sharedB.getValues());
    }

    /**
     * When the result is an argument it is written in place, unless its rotation is used by the other argument.
     */
    @Test
    void interpolate_whenTransformationResultIsAnArgument_writesInPlace() {
        final var a = transformation(axisA(), THETA_A);
        final var b = transformation(axisB(), THETA_B);
        final var expected = new EuclideanTransformation3D();
        GeometryInterpolator.interpolate(a, b, HALF, expected);

        final var first = transformation(axisA(), THETA_A);
        final var firstRotation = first.getRotation();
        GeometryInterpolator.interpolate(first, b, HALF, first);
        assertSame(firstRotation, first.getRotation());
        assertSameRotation((Quaternion) expected.getRotation(), (Quaternion) first.getRotation());

        final var second = transformation(axisB(), THETA_B);
        final var secondRotation = second.getRotation();
        GeometryInterpolator.interpolate(a, second, HALF, second);
        assertSame(secondRotation, second.getRotation());
        assertSameRotation((Quaternion) expected.getRotation(), (Quaternion) second.getRotation());

        final var shared = new Quaternion(axisA(), THETA_A);
        final var third = new EuclideanTransformation3D(shared);
        final var fourth = new EuclideanTransformation3D(shared);
        GeometryInterpolator.interpolate(third, fourth, HALF, third);
        assertNotSame(shared, third.getRotation());
        GeometryInterpolator.interpolate(third, fourth, HALF, fourth);
        assertSame(shared, fourth.getRotation());
    }

    /**
     * The euclidean overload rejects metric transformations in any argument, so that no scale is ignored, without
     * modifying the result.
     */
    @Test
    void interpolate_whenMetricTransformationGivenAsEuclidean_throwsIllegalArgumentException() {
        final var euclidean = transformation(axisA(), THETA_A);
        final EuclideanTransformation3D metric = new MetricTransformation3D(2.0);
        final var result = new EuclideanTransformation3D(new double[]{1.0, 1.0, 1.0});
        final EuclideanTransformation3D metricResult = new MetricTransformation3D(5.0);

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(metric, euclidean, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(euclidean, metric, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(euclidean, euclidean, HALF, metricResult));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(metric, metric, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(metric, metric, HALF, metricResult));

        assertArrayEquals(new double[]{1.0, 1.0, 1.0}, result.getTranslation());
        assertArrayEquals(new double[3], metricResult.getTranslation());
        assertEquals(5.0, ((MetricTransformation3D) metricResult).getScale());
        assertSameRotation(new Quaternion(), metricResult.getRotation().toQuaternion());
    }

    /**
     * A translation array shared by the result and an argument is not modified: the result receives a new one.
     *
     * @param sharedWithFirst true to share it with the first argument, false with the second one.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void interpolate_whenResultSharesTranslationWithArgument_doesNotModifyArgument(final boolean sharedWithFirst) {
        final var a = transformation(axisA(), THETA_A);
        final var b = transformation(axisB(), THETA_B);
        final var shared = sharedWithFirst ? a : b;
        final var translation = shared.getTranslation();
        final var rotation = (Quaternion) shared.getRotation();
        final var expectedTranslation = translation.clone();
        final var expectedRotation = rotation.getValues();
        final var result = new EuclideanTransformation3D(rotation, translation);

        GeometryInterpolator.interpolate(a, b, HALF, result);

        assertNotSame(translation, result.getTranslation());
        assertNotSame(rotation, result.getRotation());
        assertSame(translation, shared.getTranslation());
        assertArrayEquals(expectedTranslation, translation);
        assertArrayEquals(expectedRotation, rotation.getValues());
        assertArrayEquals(new double[]{(THETA_A + THETA_B) / 2.0, 2.0, 3.0}, result.getTranslation(), ERROR);
    }

    /**
     * A translation array shared by both arguments is not modified when the result is one of them.
     *
     * @param resultIsFirst true if the result is the first argument, false if it is the second one.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void interpolate_whenResultArgumentSharesTranslationWithTheOther_doesNotModifyTheOther(
            final boolean resultIsFirst) {
        final var translation = new double[]{1.0, 2.0, 3.0};
        final var a = new MetricTransformation3D(new Quaternion(axisA(), THETA_A), translation, 2.0);
        final var b = new MetricTransformation3D(new Quaternion(axisB(), THETA_B), translation, 4.0);
        final var result = resultIsFirst ? a : b;
        final var other = resultIsFirst ? b : a;

        GeometryInterpolator.interpolate(a, b, HALF, result);

        assertNotSame(translation, result.getTranslation());
        assertSame(translation, other.getTranslation());
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, translation);
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, result.getTranslation(), ERROR);
        assertEquals(3.0, result.getScale(), ERROR);
    }

    /**
     * Translations that are not finite are rejected without modifying the result.
     *
     * @param value invalid value.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void interpolate_whenTranslationIsNotFinite_throwsIllegalArgumentException(final double value) {
        final var valid = transformation(axisA(), THETA_A);
        final var metric = new MetricTransformation3D(2.0);
        final var result = new EuclideanTransformation3D(new double[]{1.0, 1.0, 1.0});
        final var metricResult = new MetricTransformation3D(5.0);

        for (var i = 0; i < 3; i++) {
            final var translation = new double[3];
            translation[i] = value;
            final var invalid = new EuclideanTransformation3D(translation);
            final var invalidMetric = new MetricTransformation3D(new Quaternion(), translation, 2.0);

            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(invalid, valid, HALF, result));
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(invalidMetric, metric, 0.0, metricResult));
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(metric, invalidMetric, 1.0, metricResult));
        }

        assertArrayEquals(new double[]{1.0, 1.0, 1.0}, result.getTranslation());
        assertArrayEquals(new double[3], metricResult.getTranslation());
        assertEquals(5.0, metricResult.getScale());
    }

    /**
     * Scales that are not finite are rejected without modifying the result.
     *
     * @param value invalid value.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void interpolate_whenScaleIsNotFinite_throwsIllegalArgumentException(final double value) {
        final var valid = new MetricTransformation3D(2.0);
        final var invalid = new MetricTransformation3D(value);
        final var result = new MetricTransformation3D(new Quaternion(), new double[]{1.0, 1.0, 1.0}, 5.0);

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(invalid, valid, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));

        assertArrayEquals(new double[]{1.0, 1.0, 1.0}, result.getTranslation());
        assertEquals(5.0, result.getScale());
    }

    /**
     * A transformation with a zero quaternion is rejected, without modifying the result.
     */
    @Test
    void interpolate_whenTransformationHasZeroQuaternion_throwsIllegalArgumentException() {
        final var invalid = new EuclideanTransformation3D(new Quaternion(0.0, 0.0, 0.0, 0.0));
        final var valid = transformation(axisA(), THETA_A);
        final var result = new EuclideanTransformation3D(new double[]{1.0, 1.0, 1.0});

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(invalid, valid, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));

        assertArrayEquals(new double[]{1.0, 1.0, 1.0}, result.getTranslation());
        assertSameRotation(new Quaternion(), (Quaternion) result.getRotation());
    }

    /**
     * Repeated interpolation of points, vectors and quaternions allocates no memory.
     */
    @Test
    void interpolate_whenPointsVectorsAndQuaternionsRepeated_allocatesNoMemory() {
        final var point2 = new InhomogeneousPoint2D(1.0, 2.0);
        final var point3 = new HomogeneousPoint3D(1.0, 2.0, 3.0, 1.0);
        final var result2 = new HomogeneousPoint2D();
        final var result3 = new InhomogeneousPoint3D();
        final var vector = new double[]{1.0, 2.0};
        final var result = new double[2];
        final var floatVector = new float[]{1.0f, 2.0f};
        final var floatResult = new float[2];
        final var a = new Quaternion(axisA(), THETA_A);
        final var b = new Quaternion(axisB(), THETA_B);
        final var q = new Quaternion();

        assertNoAllocations(() -> GeometryInterpolator.interpolate(point2, point2, HALF, result2));
        assertNoAllocations(() -> GeometryInterpolator.interpolate(point3, point3, HALF, result3));
        assertNoAllocations(() -> GeometryInterpolator.interpolate(vector, vector, HALF, result));
        assertNoAllocations(() -> GeometryInterpolator.interpolate(vector, 0, vector, 0, 2, HALF, result, 0));
        assertNoAllocations(() -> GeometryInterpolator.interpolate(floatVector, floatVector, HALF, floatResult));
        assertNoAllocations(
                () -> GeometryInterpolator.interpolate(floatVector, 0, floatVector, 0, 2, HALF, floatResult, 0));
        assertNoAllocations(() -> GeometryInterpolator.interpolate(a, b, HALF, q));
    }

    /**
     * Repeated interpolation of transformations with quaternion rotations allocates no memory.
     */
    @Test
    void interpolate_whenTransformationsRepeated_allocatesNoMemory() {
        final var a = transformation(axisA(), THETA_A);
        final var b = transformation(axisB(), THETA_B);
        final var result = new EuclideanTransformation3D();
        final var metricA = new MetricTransformation3D(2.0);
        final var metricB = new MetricTransformation3D(3.0);
        final var metricResult = new MetricTransformation3D();

        assertNoAllocations(() -> GeometryInterpolator.interpolate(a, b, HALF, result));
        assertNoAllocations(() -> GeometryInterpolator.interpolate(metricA, metricB, HALF, metricResult));
    }

    /**
     * Every overload rejects each of its arguments being null, without modifying the result.
     */
    @Test
    void interpolate_whenAnyArgumentIsNull_throwsIllegalArgumentException() {
        assertRejectsNull(new InhomogeneousPoint2D(1.0, 2.0), GeometryInterpolator::interpolate);
        assertRejectsNull(new InhomogeneousPoint3D(1.0, 2.0, 3.0), GeometryInterpolator::interpolate);
        assertRejectsNull(new double[]{1.0}, GeometryInterpolator::interpolate);
        assertRejectsNull(new float[]{1.0f}, GeometryInterpolator::interpolate);
        assertRejectsNull(new double[]{1.0},
                (a, b, t, result) -> GeometryInterpolator.interpolate(a, 0, b, 0, 1, t, result, 0));
        assertRejectsNull(new float[]{1.0f},
                (a, b, t, result) -> GeometryInterpolator.interpolate(a, 0, b, 0, 1, t, result, 0));
        assertRejectsNull(new Quaternion(axisA(), THETA_A), GeometryInterpolator::interpolate);
        assertRejectsNull(transformation(axisA(), THETA_A), GeometryInterpolator::interpolate);
        assertRejectsNull(new MetricTransformation3D(2.0), GeometryInterpolator::interpolate);
        assertRejectsNull(cameraA(), GeometryInterpolator::interpolate);
    }

    /**
     * The camera center, the rotation and the intrinsic parameters are interpolated, and the matrix of the result
     * is the one of a camera built with the interpolated parameters.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenCameras_givesEndsAndMiddle() throws Exception {
        final var a = cameraA();
        final var b = cameraB();
        final var result = new PinholeCamera();

        GeometryInterpolator.interpolate(a, b, 0.0, result);
        assertMatrix(a, result);

        GeometryInterpolator.interpolate(a, b, 1.0, result);
        assertMatrix(b, result);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        final var intrinsics = result.getIntrinsicParameters();
        assertEquals(150.0, intrinsics.getHorizontalFocalLength(), ERROR);
        assertEquals(160.0, intrinsics.getVerticalFocalLength(), ERROR);
        assertEquals(15.0, intrinsics.getHorizontalPrincipalPoint(), ERROR);
        assertEquals(25.0, intrinsics.getVerticalPrincipalPoint(), ERROR);
        assertEquals(0.15, intrinsics.getSkewness(), ERROR);
        assertPoint(3.0, 0.0, 5.0, result.getCameraCenter());

        final var rotation = (Quaternion) result.getCameraRotation();
        final var rotationA = new Quaternion(axisA(), THETA_A);
        final var rotationB = new Quaternion(axisB(), THETA_B);
        assertEquals(angle(rotationA, rotationB) * HALF, angle(rotationA, rotation), ERROR);
        assertEquals(angle(rotationA, rotationB) * HALF, angle(rotationB, rotation), ERROR);

        final var expected = new PinholeCamera(new PinholeCameraIntrinsicParameters(150.0, 160.0, 15.0, 25.0, 0.15),
                new Quaternion(rotation), new InhomogeneousPoint3D(3.0, 0.0, 5.0));
        assertMatrix(expected, result);

        final var point = new InhomogeneousPoint3D(0.5, -0.25, 12.0);
        assertTrue(new PinholeCamera(expected).project(point).equals(new PinholeCamera(result).project(point),
                CAMERA_ERROR));

        final var decomposed = new PinholeCamera(result.getInternalMatrix());
        decomposed.decompose();
        assertEquals(150.0, decomposed.getIntrinsicParameters().getHorizontalFocalLength(), CAMERA_ERROR);
        assertEquals(25.0, decomposed.getIntrinsicParameters().getVerticalPrincipalPoint(), CAMERA_ERROR);
        assertSameRotation(rotation, decomposed.getCameraRotation().toQuaternion());
        assertPoint(3.0, 0.0, 5.0, decomposed.getCameraCenter());
    }

    /**
     * Cameras that are not decomposed, normalized or multiplied by a negative number give the same result, and
     * they are not modified.
     *
     * @param factor factor multiplying the camera matrix.
     * @throws Exception never expected.
     */
    @ParameterizedTest
    @ValueSource(doubles = {1.0, -3.0, 1e-3})
    void interpolate_whenCamerasAreNotDecomposed_givesSameResultWithoutModifyingThem(final double factor)
            throws Exception {
        final var expected = new PinholeCamera();
        GeometryInterpolator.interpolate(cameraA(), cameraB(), HALF, expected);

        final var matrix = cameraA().getInternalMatrix();
        matrix.multiplyByScalar(factor);
        final var a = new PinholeCamera(matrix);
        final var b = new PinholeCamera(cameraB().getInternalMatrix());
        b.normalize();
        final var matrixA = a.getInternalMatrix();
        final var matrixB = b.getInternalMatrix();
        final var result = new PinholeCamera();

        GeometryInterpolator.interpolate(a, b, HALF, result);

        assertMatrix(expected, result);
        assertArrayEquals(matrixA.getBuffer(), a.getInternalMatrix().getBuffer());
        assertArrayEquals(matrixB.getBuffer(), b.getInternalMatrix().getBuffer());
        assertFalse(a.isNormalized());
        assertFalse(a.areIntrinsicParametersAvailable());
        assertFalse(a.isCameraRotationAvailable());
        assertFalse(a.isCameraCenterAvailable());
        assertFalse(b.areIntrinsicParametersAvailable());
    }

    /**
     * Any class of camera rotation can be interpolated, and the arguments are not modified.
     *
     * @param type class of rotation.
     * @throws Exception never expected.
     */
    @ParameterizedTest
    @EnumSource(Rotation3DType.class)
    void interpolate_whenCamerasHaveAnyRotation_givesSameResult(final Rotation3DType type) throws Exception {
        final var expected = new PinholeCamera();
        GeometryInterpolator.interpolate(cameraA(), cameraB(), HALF, expected);

        final var rotation = rotation(type, axisA(), THETA_A);
        final var a = camera(100.0, rotation, 1.0, 2.0, 3.0);
        final var matrix = a.getInternalMatrix();
        final var result = new PinholeCamera();

        GeometryInterpolator.interpolate(a, cameraB(), HALF, result);

        assertMatrix(expected, result);
        assertSame(rotation, a.getCameraRotation());
        assertArrayEquals(matrix.getBuffer(), a.getInternalMatrix().getBuffer());
    }

    /**
     * Cached parameters that no longer correspond to the camera matrix are ignored.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenCachedParametersAreOutdated_usesCameraMatrix() throws Exception {
        final var result = new PinholeCamera();

        final var rotated = cameraA();
        rotated.rotate(new Quaternion(axisB(), THETA_B));
        GeometryInterpolator.interpolate(rotated, cameraB(), 0.0, result);
        assertMatrix(rotated, result);

        final var zoomed = cameraA();
        zoomed.setIntrinsicParameters(new PinholeCameraIntrinsicParameters(300.0, 320.0, 10.0, 20.0, 0.1));
        GeometryInterpolator.interpolate(cameraB(), zoomed, 1.0, result);
        assertMatrix(zoomed, result);

        final var moved = cameraA();
        moved.setXAxisVanishingPoint(new HomogeneousPoint2D(100.0, 2.0, 0.5));
        GeometryInterpolator.interpolate(moved, cameraB(), 0.0, result);
        assertMatrix(moved, result);

        final var partiallyCached = new PinholeCamera(cameraA().getInternalMatrix());
        partiallyCached.decompose(true, false);
        GeometryInterpolator.interpolate(partiallyCached, cameraB(), 0.0, result);
        assertMatrix(cameraA(), result);

        final var onlyCenter = new PinholeCamera(cameraA().getInternalMatrix());
        onlyCenter.decompose(false, true);
        GeometryInterpolator.interpolate(onlyCenter, cameraB(), 0.0, result);
        assertMatrix(cameraA(), result);
    }

    /**
     * Instances of parameters shared by the result and an argument are not modified.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenCameraResultSharesParameters_doesNotModifyThem() throws Exception {
        final var intrinsics = new PinholeCameraIntrinsicParameters(100.0, 110.0, 10.0, 20.0, 0.1);
        final var rotation = new Quaternion(axisA(), THETA_A);
        final var center = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var a = new PinholeCamera(intrinsics, rotation, center);
        final var result = new PinholeCamera(intrinsics, rotation, center);

        GeometryInterpolator.interpolate(a, cameraB(), HALF, result);
        GeometryInterpolator.interpolate(a, cameraB(), HALF, result);

        assertEquals(100.0, intrinsics.getHorizontalFocalLength());
        assertArrayEquals(new Quaternion(axisA(), THETA_A).getValues(), rotation.getValues());
        assertPoint(1.0, 2.0, 3.0, center);
        assertMatrix(cameraA(), a);
    }

    /**
     * The result of a camera interpolation can be one of the arguments.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenCameraResultIsAnArgument_givesMiddle() throws Exception {
        final var expected = new PinholeCamera();
        GeometryInterpolator.interpolate(cameraA(), cameraB(), HALF, expected);

        final var a = cameraA();
        GeometryInterpolator.interpolate(a, cameraB(), HALF, a);
        assertMatrix(expected, a);

        final var b = new PinholeCamera(cameraB().getInternalMatrix());
        GeometryInterpolator.interpolate(cameraA(), b, HALF, b);
        assertMatrix(expected, b);

        // both arguments and the result are the same interpolated camera
        GeometryInterpolator.interpolate(b, b, HALF, b);
        assertMatrix(expected, b);
    }

    /**
     * Cameras without finite centre or that cannot be decomposed, and invalid factors, are rejected without
     * modifying the result.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenCameraIsInvalid_throwsIllegalArgumentException() throws Exception {
        final var affineMatrix = new Matrix(3, 4);
        affineMatrix.setElementAt(0, 0, 1.0);
        affineMatrix.setElementAt(1, 1, 1.0);
        affineMatrix.setElementAt(2, 3, 1.0);
        final var affine = new PinholeCamera(affineMatrix);
        final var nanMatrix = cameraA().getInternalMatrix();
        nanMatrix.setElementAt(0, 0, Double.NaN);
        final var nan = new PinholeCamera(nanMatrix);
        final var infiniteMatrix = cameraA().getInternalMatrix();
        infiniteMatrix.setElementAt(1, 3, Double.POSITIVE_INFINITY);
        final var infinite = new PinholeCamera(infiniteMatrix);
        final var valid = cameraA();
        final var result = new PinholeCamera();
        final var matrix = result.getInternalMatrix();

        for (final var invalid : new PinholeCamera[]{affine, nan, infinite}) {
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(invalid, valid, HALF, result));
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));
        }
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, valid, Double.NaN, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, valid, 1.5, result));

        assertArrayEquals(matrix.getBuffer(), result.getInternalMatrix().getBuffer());
        assertFalse(result.areIntrinsicParametersAvailable());
    }

    /**
     * Repeated interpolation of decomposed cameras with quaternion rotations allocates no memory.
     */
    @Test
    void interpolate_whenDecomposedCamerasRepeated_allocatesNoMemory() {
        final var a = cameraA();
        final var b = cameraB();
        final var result = new PinholeCamera();

        assertNoAllocations(() -> GeometryInterpolator.interpolate(a, b, HALF, result));
    }

    /**
     * Every model is interpolated linearly, exactly at both ends, without modifying the arguments.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenDistortions_givesEndsAndMiddle(final DistortionKind kind) {
        for (final var inverse : new boolean[]{false, true}) {
            final var a = distortion(kind, 0, inverse);
            final var b = distortion(kind, 1, inverse);
            final var result = distortion(kind, 2, inverse);
            final var stateA = state(a);
            final var stateB = state(b);

            GeometryInterpolator.interpolate(a, b, 0.0, result);
            assertArrayEquals(stateA, state(result));
            GeometryInterpolator.interpolate(a, b, 1.0, result);
            assertArrayEquals(stateB, state(result));
            GeometryInterpolator.interpolate(a, b, HALF, result);
            assertArrayEquals(middle(stateA, stateB), state(result), ERROR);

            assertArrayEquals(stateA, state(a));
            assertArrayEquals(stateB, state(b));
        }
    }

    /**
     * The result can be one of the arguments.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenDistortionResultIsAnArgument_givesMiddle(final DistortionKind kind) {
        for (final var inverse : new boolean[]{false, true}) {
            final var expected = middle(state(distortion(kind, 0, inverse)), state(distortion(kind, 1, inverse)));

            final var a = distortion(kind, 0, inverse);
            final var b = distortion(kind, 1, inverse);
            GeometryInterpolator.interpolate(a, b, HALF, a);
            assertArrayEquals(expected, state(a), ERROR);
            assertArrayEquals(state(distortion(kind, 1, inverse)), state(b));

            final var other = distortion(kind, 0, inverse);
            GeometryInterpolator.interpolate(other, b, HALF, b);
            assertArrayEquals(expected, state(b), ERROR);
            assertArrayEquals(state(distortion(kind, 0, inverse)), state(other));
        }
    }

    /**
     * An inverse result wrapping the instance that an argument wraps receives its own copy, so that the argument is
     * not modified.
     */
    @Test
    void interpolate_whenInverseResultSharesWrappedDistortion_doesNotModifyArgument() {
        final var wrappedA = new DivisionDistortion(-0.1);
        final var wrappedB = new DivisionDistortion(-0.3);
        final var a = new InverseDistortion(new InverseDistortion(wrappedA));
        final var b = new InverseDistortion(new InverseDistortion(wrappedB));

        for (final var shared : List.of(wrappedA, wrappedB)) {
            final var result = new InverseDistortion(new InverseDistortion(shared));

            GeometryInterpolator.interpolate((Distortion) a, b, HALF, result);

            assertEquals(-0.1, wrappedA.getLambda());
            assertEquals(-0.3, wrappedB.getLambda());
            assertArrayEquals(new double[]{-0.2}, result.getParameters(), ERROR);
        }

        // the result is the first argument, and it shares its wrapped distortion with the second one
        final var first = new InverseDistortion(wrappedB);
        final var second = new InverseDistortion(wrappedB);
        final var third = new InverseDistortion(wrappedA);
        GeometryInterpolator.interpolate(third, second, HALF, third);
        assertSame(wrappedA, third.getDistortion());

        GeometryInterpolator.interpolate(first, second, HALF, first);
        assertNotSame(wrappedB, first.getDistortion());
        assertSame(wrappedB, second.getDistortion());
        assertEquals(-0.3, wrappedB.getLambda());
    }

    /**
     * A radial result keeps a null center only when it was null and the interpolated one is the origin, and points
     * of other objects are not written.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenRadialCentersAreNull_treatsThemAsOrigin() throws Exception {
        final var a = new RadialDistortion(0.1, 0.2);
        final var b = new RadialDistortion(0.3, 0.4);
        final var result = new RadialDistortion(0.0, 0.0);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertNull(result.getCenter());

        final var center = new InhomogeneousPoint2D(4.0, 6.0);
        b.setCenter(center);
        result.setCenter(center);
        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertNotSame(center, result.getCenter());
        assertEquals(2.0, result.getCenter().getInhomX(), ERROR);
        assertEquals(3.0, result.getCenter().getInhomY(), ERROR);
        assertEquals(4.0, center.getInhomX());
        assertEquals(6.0, center.getInhomY());
        assertNull(a.getCenter());

        GeometryInterpolator.interpolate(a, a, HALF, result);
        assertEquals(0.0, result.getCenter().getInhomX());
        assertEquals(0.0, result.getCenter().getInhomY());
    }

    /**
     * Radial values that are not finite, and interpolated intrinsic parameters that cannot be inverted, are rejected
     * without modifying the result.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenRadialValuesAreInvalid_throwsIllegalArgumentException() throws Exception {
        final var valid = new RadialDistortion(new double[]{0.1, 0.2}, null, 1.0, 1.0, 0.0);
        final var negative = new RadialDistortion(new double[]{0.1, 0.2}, null, -1.0, 1.0, 0.0);
        final var nanParameters = new RadialDistortion(new double[]{Double.NaN, 0.2});
        final var infiniteCenter = new RadialDistortion(0.1, 0.2);
        final var center = new InhomogeneousPoint2D(1.0, 2.0);
        infiniteCenter.setCenter(center);
        center.setInhomogeneousCoordinates(Double.POSITIVE_INFINITY, 2.0);
        final var result = new RadialDistortion(new double[]{0.5, 0.6}, null, 3.0, 4.0, 0.5);
        final var expected = state(result);

        for (final var invalid : List.of(negative, nanParameters, infiniteCenter)) {
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));
            assertArrayEquals(expected, state(result));
        }
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(nanParameters, valid, 1.0, result));
        assertArrayEquals(expected, state(result));
        assertNull(result.getCenter());
    }

    /**
     * Distortions of another class, kind or number of parameters, and inverse mixed with non-inverse ones, are
     * rejected, as well as null arguments and invalid factors, without modifying the result.
     */
    @Test
    void interpolate_whenDistortionsDoNotMatch_throwsIllegalArgumentException() {
        final Distortion division = new DivisionDistortion(-0.1);
        final Distortion fieldOfView = new FieldOfViewDistortion(0.5);
        final Distortion inverse = new InverseDistortion(new DivisionDistortion(-0.1));
        final Distortion inverseFieldOfView = new InverseDistortion(new FieldOfViewDistortion(0.5));
        final Distortion twiceInverse = new InverseDistortion(new InverseDistortion(new DivisionDistortion(-0.1)));
        final Distortion radial = new RadialDistortion(0.1, 0.2);
        final Distortion longRadial = new RadialDistortion(new double[]{0.1, 0.2, 0.3});

        final var mismatched = List.of(
                List.of(fieldOfView, division, division),
                List.of(division, fieldOfView, division),
                List.of(division, division, fieldOfView),
                List.of(inverse, division, division),
                List.of(division, division, inverse),
                List.of(inverse, inverseFieldOfView, inverse),
                List.of(inverse, inverse, inverseFieldOfView),
                List.of(twiceInverse, inverse, inverse),
                List.of(inverse, inverse, twiceInverse),
                List.of(twiceInverse, twiceInverse, inverse),
                List.of(radial, longRadial, radial),
                List.of(radial, radial, longRadial));
        for (final var values : mismatched) {
            final var result = values.get(2);
            final var expected = state(result);
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(values.get(0), values.get(1), HALF, result));
            assertArrayEquals(expected, state(result));
        }

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(null, division, HALF, division));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(division, null, HALF, division));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(division, division, HALF, (Distortion) null));
        for (final var t : new double[]{-0.1, 1.1, Double.NaN}) {
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(division, division, t, division));
        }
    }

    /**
     * Distorted cameras interpolate their cameras and distortions, without modifying the arguments.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenDistortedCameras_givesEndsAndMiddle(final DistortionKind kind) {
        final var a = distortedCamera(kind, 0);
        final var b = distortedCamera(kind, 1);
        final var result = new DistortedPinholeCamera(new PinholeCamera(), distortion(kind, 2, false));
        final var camera = result.getCamera();
        final var distortion = result.getDistortion();
        final var stateA = state(a);
        final var stateB = state(b);

        for (final var t : new double[]{0.0, HALF, 1.0}) {
            GeometryInterpolator.interpolate(a, b, t, result);
            assertInterpolated(a, b, t, result);
        }

        assertSame(camera, result.getCamera());
        assertSame(distortion, result.getDistortion());
        assertArrayEquals(stateA, state(a));
        assertArrayEquals(stateB, state(b));
    }

    /**
     * The result can be one of the arguments.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenDistortedCameraResultIsAnArgument_givesMiddle(final DistortionKind kind) {
        final var a = distortedCamera(kind, 0);
        final var b = distortedCamera(kind, 1);

        final var first = distortedCamera(kind, 0);
        GeometryInterpolator.interpolate(first, b, HALF, first);
        assertInterpolated(a, b, HALF, first);

        final var second = distortedCamera(kind, 1);
        GeometryInterpolator.interpolate(a, second, HALF, second);
        assertInterpolated(a, b, HALF, second);

        assertArrayEquals(state(distortedCamera(kind, 0)), state(a));
        assertArrayEquals(state(distortedCamera(kind, 1)), state(b));
    }

    /**
     * A camera or a distortion instance shared by the result and an argument is not modified: the result receives
     * its own instance.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenResultSharesInstancesWithArgument_doesNotModifyArgument(final DistortionKind kind) {
        final var a = distortedCamera(kind, 0);
        final var b = distortedCamera(kind, 1);
        final var stateA = state(a);
        final var stateB = state(b);

        for (final var shared : List.of(a, b)) {
            final var result = new DistortedPinholeCamera(shared.getCamera(), shared.getDistortion());

            GeometryInterpolator.interpolate(a, b, HALF, result);

            assertNotSame(shared.getCamera(), result.getCamera());
            assertNotSame(shared.getDistortion(), result.getDistortion());
            assertInterpolated(a, b, HALF, result);
            assertArrayEquals(stateA, state(a));
            assertArrayEquals(stateB, state(b));
        }

        // the result is an argument, and it shares both instances with the other one
        final var other = new DistortedPinholeCamera(a.getCamera(), a.getDistortion());
        final var result = new DistortedPinholeCamera(a.getCamera(), a.getDistortion());
        GeometryInterpolator.interpolate(result, other, HALF, result);
        assertNotSame(other.getCamera(), result.getCamera());
        assertNotSame(other.getDistortion(), result.getDistortion());
        assertArrayEquals(stateA, state(other));
    }

    /**
     * Nothing is written when either the cameras or the distortions cannot be interpolated.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenDistortedCameraIsInvalid_throwsIllegalArgumentException() throws Exception {
        final var valid = distortedCamera(DistortionKind.DIVISION_DISTORTION, 0);
        final var invalidCamera = new DistortedPinholeCamera(new PinholeCamera(new Matrix(3, 4)),
                new DivisionDistortion(-0.2));
        final var invalidDistortion = new DistortedPinholeCamera(camera(1), new FieldOfViewDistortion(0.5));
        final var radial = new DistortedPinholeCamera(camera(0),
                new RadialDistortion(new double[]{0.1}, null, 1.0, 1.0, 0.0));
        final var negativeRadial = new DistortedPinholeCamera(camera(1),
                new RadialDistortion(new double[]{0.1}, null, -1.0, 1.0, 0.0));
        final var result = distortedCamera(DistortionKind.DIVISION_DISTORTION, 2);
        final var shared = new DistortedPinholeCamera(valid.getCamera(), valid.getDistortion());
        final var radialResult = new DistortedPinholeCamera(camera(2), new RadialDistortion(new double[]{0.7}));
        final var expected = state(result);
        final var expectedRadial = state(radialResult);
        final var camera = shared.getCamera();
        final var distortion = shared.getDistortion();

        for (final var invalid : List.of(invalidCamera, invalidDistortion)) {
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(invalid, valid, HALF, result));
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(valid, invalid, HALF, shared));
        }
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(radial, negativeRadial, HALF, radialResult));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(null, valid, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, null, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, valid, HALF, (DistortedPinholeCamera) null));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, valid, Double.NaN, result));

        assertArrayEquals(expected, state(result));
        assertArrayEquals(expectedRadial, state(radialResult));
        assertSame(camera, shared.getCamera());
        assertSame(distortion, shared.getDistortion());
    }

    /**
     * Repeated interpolation of normalised distortions and of distorted cameras creates no objects.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void interpolate_whenDistortionsRepeated_allocatesNoMemory(final DistortionKind kind) {
        for (final var inverse : new boolean[]{false, true}) {
            final var a = distortion(kind, 0, inverse);
            final var b = distortion(kind, 1, inverse);
            final var result = distortion(kind, 2, inverse);

            assertNoAllocations(() -> GeometryInterpolator.interpolate(a, b, HALF, result));
        }

        final var a = distortedCamera(kind, 0);
        final var b = distortedCamera(kind, 1);
        final var result = distortedCamera(kind, 2);
        assertNoAllocations(() -> GeometryInterpolator.interpolate(a, b, HALF, result));
    }

    /**
     * Asserts that an interpolation rejects each of its three instances being null.
     *
     * @param value        valid instance used as the other arguments.
     * @param interpolator interpolation to be checked.
     * @param <T>          type of the values.
     */
    private static <T> void assertRejectsNull(final T value, final Interpolation<T> interpolator) {
        assertThrows(IllegalArgumentException.class, () -> interpolator.apply(null, value, HALF, value));
        assertThrows(IllegalArgumentException.class, () -> interpolator.apply(value, null, HALF, value));
        assertThrows(IllegalArgumentException.class, () -> interpolator.apply(value, value, HALF, null));
    }

    /**
     * Gets the axis of the first rotation.
     *
     * @return the axis.
     */
    private static double[] axisA() {
        return new double[]{0.0, 0.6, 0.8};
    }

    /**
     * Gets the axis of the second rotation.
     *
     * @return the axis.
     */
    private static double[] axisB() {
        return new double[]{0.8, 0.0, -0.6};
    }

    /**
     * Creates a rotation of the given class.
     *
     * @param type  class of rotation.
     * @param axis  rotation axis.
     * @param theta rotation angle.
     * @return the rotation.
     */
    private static Rotation3D rotation(final Rotation3DType type, final double[] axis, final double theta) {
        final var result = Rotation3D.create(type);
        result.setAxisAndRotation(axis, theta);
        return result;
    }

    /**
     * Creates a euclidean transformation with a quaternion rotation.
     *
     * @param axis  rotation axis.
     * @param theta rotation angle.
     * @return the transformation.
     */
    private static EuclideanTransformation3D transformation(final double[] axis, final double theta) {
        return new EuclideanTransformation3D(new Quaternion(axis, theta), new double[]{theta, 2.0, 3.0});
    }

    /**
     * Creates the first camera.
     *
     * @return the camera.
     */
    private static PinholeCamera cameraA() {
        return camera(100.0, new Quaternion(axisA(), THETA_A), 1.0, 2.0, 3.0);
    }

    /**
     * Creates the second camera.
     *
     * @return the camera.
     */
    private static PinholeCamera cameraB() {
        return new PinholeCamera(new PinholeCameraIntrinsicParameters(200.0, 210.0, 20.0, 30.0, 0.2),
                new Quaternion(axisB(), THETA_B), new InhomogeneousPoint3D(5.0, -2.0, 7.0));
    }

    /**
     * Creates a camera.
     *
     * @param horizontalFocalLength horizontal focal length.
     * @param rotation              camera rotation.
     * @param x                     x coordinate of the center.
     * @param y                     y coordinate of the center.
     * @param z                     z coordinate of the center.
     * @return the camera.
     */
    private static PinholeCamera camera(final double horizontalFocalLength, final Rotation3D rotation,
                                        final double x, final double y, final double z) {
        return new PinholeCamera(new PinholeCameraIntrinsicParameters(horizontalFocalLength, 110.0, 10.0, 20.0, 0.1),
                rotation, new InhomogeneousPoint3D(x, y, z));
    }

    /**
     * Asserts that two cameras have the same matrix up to a positive or negative scale, being the actual one
     * normalized with positive sign.
     *
     * @param expected expected camera.
     * @param actual   actual camera.
     */
    private static void assertMatrix(final PinholeCamera expected, final PinholeCamera actual) {
        final var e = expected.getInternalMatrix();
        final var a = actual.getInternalMatrix();
        var dot = 0.0;
        var sqrNorm = 0.0;
        for (var j = 0; j < 3; j++) {
            dot += a.getElementAt(2, j) * e.getElementAt(2, j);
            sqrNorm += e.getElementAt(2, j) * e.getElementAt(2, j);
        }
        e.multiplyByScalar(dot / sqrNorm);
        assertArrayEquals(e.getBuffer(), a.getBuffer(), CAMERA_ERROR);
    }

    /**
     * Computes the angle of the rotation that goes from one rotation to another.
     *
     * @param a first rotation.
     * @param b second rotation.
     * @return the angle in radians.
     */
    private static double angle(final Quaternion a, final Quaternion b) {
        final var va = a.getValues();
        final var vb = b.getValues();
        var dot = 0.0;
        var normA = 0.0;
        var normB = 0.0;
        for (var i = 0; i < va.length; i++) {
            dot += va[i] * vb[i];
            normA += va[i] * va[i];
            normB += vb[i] * vb[i];
        }
        return 2.0 * Math.acos(Math.min(1.0, Math.abs(dot) / Math.sqrt(normA * normB)));
    }

    /**
     * Asserts that two quaternions represent the same rotation, up to their sign.
     *
     * @param expected expected rotation.
     * @param actual   actual rotation.
     */
    private static void assertSameRotation(final Quaternion expected, final Quaternion actual) {
        final var e = expected.getValues();
        final var a = actual.getValues();
        var dot = 0.0;
        for (var i = 0; i < e.length; i++) {
            dot += e[i] * a[i];
        }
        assertTrue(Math.abs(dot) > 1.0 - ERROR, "dot: " + dot);
    }

    /**
     * Asserts the inhomogeneous coordinates of a 2D point.
     *
     * @param x     expected x coordinate.
     * @param y     expected y coordinate.
     * @param point point to be checked.
     */
    private static void assertPoint(final double x, final double y, final Point2D point) {
        assertEquals(x, point.getInhomX(), ERROR);
        assertEquals(y, point.getInhomY(), ERROR);
    }

    /**
     * Asserts the inhomogeneous coordinates of a 3D point.
     *
     * @param x     expected x coordinate.
     * @param y     expected y coordinate.
     * @param z     expected z coordinate.
     * @param point point to be checked.
     */
    private static void assertPoint(final double x, final double y, final double z, final Point3D point) {
        assertEquals(x, point.getInhomX(), ERROR);
        assertEquals(y, point.getInhomY(), ERROR);
        assertEquals(z, point.getInhomZ(), ERROR);
    }

    /**
     * Creates a distortion.
     *
     * @param kind    kind of distortion.
     * @param index   value changing its parameters.
     * @param inverse true to wrap it into an inverse distortion.
     * @return the distortion.
     */
    private static Distortion distortion(final DistortionKind kind, final int index, final boolean inverse) {
        final var length = kind == DistortionKind.BROWN_RADIAL_DISTORTION ? 2 : kind.getNumParameters();
        final var parameters = new double[length];
        for (var i = 0; i < length; i++) {
            parameters[i] = 0.3 + 0.2 * index + 0.01 * i;
        }
        final var result = Distortion.create(kind, parameters);
        if (result instanceof RadialDistortion radial) {
            try {
                radial.setIntrinsic(new InhomogeneousPoint2D(1.0 + index, 2.0 - index), 10.0 + index,
                        11.0 - index, 0.1 * index);
            } catch (final Exception e) {
                throw new IllegalStateException(e);
            }
        }
        return inverse ? new InverseDistortion(result) : result;
    }

    /**
     * Creates a decomposed camera with a quaternion rotation.
     *
     * @param index value changing its parameters.
     * @return the camera.
     */
    private static PinholeCamera camera(final int index) {
        return new PinholeCamera(
                new PinholeCameraIntrinsicParameters(100.0 + 10.0 * index, 110.0, 10.0 + index, 20.0, 0.1),
                new Quaternion(new double[]{0.0, 0.6, 0.8}, 0.3 + 0.4 * index),
                new InhomogeneousPoint3D(index, 2.0, -3.0));
    }

    /**
     * Creates a distorted camera.
     *
     * @param kind  kind of distortion.
     * @param index value changing its parameters.
     * @return the distorted camera.
     */
    private static DistortedPinholeCamera distortedCamera(final DistortionKind kind, final int index) {
        return new DistortedPinholeCamera(camera(index), distortion(kind, index, false));
    }

    /**
     * Gets the whole state of a distortion.
     *
     * @param value distortion.
     * @return its parameters, followed by the intrinsic parameters of a radial one.
     */
    private static double[] state(final Distortion value) {
        var inner = value;
        while (inner instanceof InverseDistortion inverse) {
            inner = inverse.getDistortion();
        }
        final var parameters = inner.getParameters();
        if (inner instanceof RadialDistortion radial) {
            final var result = Arrays.copyOf(parameters, parameters.length + 5);
            final var center = radial.getCenter();
            result[parameters.length] = center != null ? center.getInhomX() : 0.0;
            result[parameters.length + 1] = center != null ? center.getInhomY() : 0.0;
            result[parameters.length + 2] = radial.getHorizontalFocalLength();
            result[parameters.length + 3] = radial.getVerticalFocalLength();
            result[parameters.length + 4] = radial.getSkew();
            return result;
        }
        return parameters;
    }

    /**
     * Gets the state of a distorted camera.
     *
     * @param value distorted camera.
     * @return the camera matrix followed by the state of the distortion.
     */
    private static double[] state(final DistortedPinholeCamera value) {
        final var matrix = value.getCamera().getInternalMatrix().getBuffer();
        final var distortion = state(value.getDistortion());
        final var result = Arrays.copyOf(matrix, matrix.length + distortion.length);
        System.arraycopy(distortion, 0, result, matrix.length, distortion.length);
        return result;
    }

    /**
     * Computes the mean of two states.
     *
     * @param a first state.
     * @param b second state.
     * @return the mean.
     */
    private static double[] middle(final double[] a, final double[] b) {
        final var result = new double[a.length];
        for (var i = 0; i < a.length; i++) {
            result[i] = HALF * (a[i] + b[i]);
        }
        return result;
    }

    /**
     * Asserts that a distorted camera is the interpolation of two others.
     *
     * @param a      first distorted camera.
     * @param b      second distorted camera.
     * @param t      interpolation factor.
     * @param result distorted camera to be checked.
     */
    private static void assertInterpolated(final DistortedPinholeCamera a, final DistortedPinholeCamera b,
                                           final double t, final DistortedPinholeCamera result) {
        final var camera = new PinholeCamera();
        GeometryInterpolator.interpolate(a.getCamera(), b.getCamera(), t, camera);
        assertArrayEquals(camera.getInternalMatrix().getBuffer(),
                result.getCamera().getInternalMatrix().getBuffer(), DISTORTED_CAMERA_ERROR);

        final var first = state(a.getDistortion());
        final var second = state(b.getDistortion());
        final var expected = new double[first.length];
        for (var i = 0; i < expected.length; i++) {
            expected[i] = (1.0 - t) * first[i] + t * second[i];
        }
        assertArrayEquals(expected, state(result.getDistortion()), ERROR);
    }

    /**
     * Asserts that an action allocates no memory once it has been run repeatedly.
     *
     * @param action action to be run.
     */
    private static void assertNoAllocations(final Runnable action) {
        final var bean = allocationBean();
        for (var i = 0; i < WARM_UP_CALLS; i++) {
            action.run();
        }
        final var before = bean.getCurrentThreadAllocatedBytes();
        for (var i = 0; i < MEASURED_CALLS; i++) {
            action.run();
        }
        final var allocated = bean.getCurrentThreadAllocatedBytes() - before;

        // less than one byte per call, to ignore unrelated allocations of the JVM
        assertTrue(allocated < MEASURED_CALLS, "allocated bytes: " + allocated);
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
     * Interpolation between two values.
     *
     * @param <T> type of the values.
     */
    @FunctionalInterface
    private interface Interpolation<T> {

        /**
         * Interpolates two values.
         *
         * @param a      first value.
         * @param b      second value.
         * @param t      interpolation factor.
         * @param result instance receiving the result.
         */
        void apply(T a, T b, double t, T result);
    }
}
