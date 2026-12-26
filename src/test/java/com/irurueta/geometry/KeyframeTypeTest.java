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
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests for {@link KeyframeType}.
 */
class KeyframeTypeTest {

    /**
     * Tolerance for computed values.
     */
    private static final double ERROR = 1e-12;

    /**
     * Tolerance for values of cameras.
     */
    private static final double CAMERA_ERROR = 1e-8;

    /**
     * Position in the arrays where components are stored.
     */
    private static final int OFFSET = 2;

    /**
     * Rotation angle, in radians.
     */
    private static final double THETA = 0.7;

    /**
     * Components of a transformation: translation and the axis of its rotation.
     */
    private static final double[] TRANSLATION = {1.0, 2.0, 3.0};

    /**
     * Each type has its number of components and its rotation position.
     */
    @Test
    void constants_whenQueried_haveComponentsAndRotationPosition() {
        assertType(2, -1, KeyframeType.POINT_2D);
        assertType(3, -1, KeyframeType.POINT_3D);
        assertType(5, -1, KeyframeType.vector(5));
        assertType(4, -1, KeyframeType.floatVector(4));
        assertType(4, 0, KeyframeType.QUATERNION);
        assertType(7, 3, KeyframeType.EUCLIDEAN_TRANSFORMATION_3D);
        assertType(8, 3, KeyframeType.METRIC_TRANSFORMATION_3D);
        assertType(12, 3, KeyframeType.PINHOLE_CAMERA);
    }

    /**
     * Points are stored in inhomogeneous coordinates.
     */
    @Test
    void read_whenPoints_storesInhomogeneousCoordinates() {
        final var point2D = new HomogeneousPoint2D(2.0, 4.0, 2.0);
        final var point3D = new HomogeneousPoint3D(2.0, 4.0, 6.0, 2.0);

        assertArrayEquals(new double[]{1.0, 2.0}, read(KeyframeType.POINT_2D, point2D), ERROR);
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, read(KeyframeType.POINT_3D, point3D), ERROR);
        assertEquals(2.0, point2D.getW());
        assertEquals(2.0, point3D.getW());

        final var result2D = new InhomogeneousPoint2D();
        final var result3D = new HomogeneousPoint3D();
        KeyframeType.POINT_2D.write(new double[]{0.0, 0.0, 5.0, 6.0}, OFFSET, result2D);
        KeyframeType.POINT_3D.write(new double[]{0.0, 0.0, 5.0, 6.0, 7.0}, OFFSET, result3D);
        assertArrayEquals(new double[]{5.0, 6.0}, read(KeyframeType.POINT_2D, result2D), ERROR);
        assertArrayEquals(new double[]{5.0, 6.0, 7.0}, read(KeyframeType.POINT_3D, result3D), ERROR);
    }

    /**
     * Vectors are stored as they are.
     */
    @Test
    void read_whenVectors_storesComponents() {
        final var vector = new double[]{1.0, Double.NaN, 3.0};
        final var floatVector = new float[]{1.5f, -2.5f};

        assertArrayEquals(vector, read(KeyframeType.vector(3), vector));
        assertArrayEquals(new double[]{1.5, -2.5}, read(KeyframeType.floatVector(2), floatVector));

        final var result = new double[3];
        final var floatResult = new float[2];
        KeyframeType.vector(3).write(new double[]{0.0, 0.0, 4.0, 5.0, 6.0}, OFFSET, result);
        KeyframeType.floatVector(2).write(new double[]{0.0, 0.0, 4.5, 5.5}, OFFSET, floatResult);
        assertArrayEquals(new double[]{4.0, 5.0, 6.0}, result);
        assertArrayEquals(new float[]{4.5f, 5.5f}, floatResult);
    }

    /**
     * Quaternions are stored with the scalar part first.
     */
    @Test
    void read_whenQuaternion_storesScalarPartFirst() {
        final var q = new Quaternion(1.0, 2.0, 3.0, 4.0);

        final var values = read(KeyframeType.QUATERNION, q);

        assertArrayEquals(new double[]{1.0, 2.0, 3.0, 4.0}, values);
        final var result = new Quaternion();
        KeyframeType.QUATERNION.write(new double[]{0.0, 0.0, 5.0, 6.0, 7.0, 8.0}, OFFSET, result);
        assertArrayEquals(new double[]{5.0, 6.0, 7.0, 8.0}, result.getValues());
    }

    /**
     * Transformations store translation, rotation and scale, whatever the class of their rotation, and writing the
     * components into a transformation gives the same value.
     *
     * @param rotationType class of rotation.
     */
    @ParameterizedTest
    @EnumSource(Rotation3DType.class)
    void read_whenTransformations_storesTranslationRotationAndScale(final Rotation3DType rotationType) {
        final var rotation = rotation(rotationType);
        final var quaternion = rotation.toQuaternion();
        final var euclidean = new EuclideanTransformation3D(rotation, TRANSLATION.clone());
        final var metric = new MetricTransformation3D(rotation, TRANSLATION.clone(), 2.5);
        final var expected = new double[]{1.0, 2.0, 3.0, quaternion.getA(), quaternion.getB(), quaternion.getC(),
                quaternion.getD()};

        final var euclideanValues = read(KeyframeType.EUCLIDEAN_TRANSFORMATION_3D, euclidean);
        final var metricValues = read(KeyframeType.METRIC_TRANSFORMATION_3D, metric);

        assertArrayEquals(expected, euclideanValues, ERROR);
        assertArrayEquals(expected, Arrays.copyOf(metricValues, expected.length), ERROR);
        assertEquals(2.5, metricValues[expected.length]);
        assertSame(rotation, euclidean.getRotation());
        assertArrayEquals(TRANSLATION, euclidean.getTranslation());

        final var euclideanResult = new EuclideanTransformation3D(rotation(rotationType), new double[3]);
        final var metricResult = new MetricTransformation3D();
        KeyframeType.EUCLIDEAN_TRANSFORMATION_3D.write(euclideanValues, 0, euclideanResult);
        final var written = euclideanResult.getRotation();
        KeyframeType.EUCLIDEAN_TRANSFORMATION_3D.write(euclideanValues, 0, euclideanResult);
        KeyframeType.METRIC_TRANSFORMATION_3D.write(metricValues, 0, metricResult);

        assertSame(written, euclideanResult.getRotation());
        assertArrayEquals(euclideanValues, read(KeyframeType.EUCLIDEAN_TRANSFORMATION_3D, euclideanResult), ERROR);
        assertArrayEquals(metricValues, read(KeyframeType.METRIC_TRANSFORMATION_3D, metricResult), ERROR);
    }

    /**
     * Cameras store center, rotation and intrinsic parameters, without modifying a camera that is not decomposed.
     *
     * @throws Exception never expected.
     */
    @Test
    void read_whenCameraIsNotDecomposed_storesParametersWithoutModifyingIt() throws Exception {
        final var rotation = new Quaternion(axis(), THETA);
        final var matrix = new PinholeCamera(new PinholeCameraIntrinsicParameters(100.0, 110.0, 10.0, 20.0, 0.1),
                rotation, new InhomogeneousPoint3D(1.0, 2.0, 3.0)).getInternalMatrix();
        final var camera = new PinholeCamera(matrix);

        final var values = read(KeyframeType.PINHOLE_CAMERA, camera);

        assertArrayEquals(new double[]{1.0, 2.0, 3.0, rotation.getA(), rotation.getB(), rotation.getC(),
                rotation.getD(), 100.0, 110.0, 10.0, 20.0, 0.1}, values, CAMERA_ERROR);
        assertArrayEquals(matrix.getBuffer(), camera.getInternalMatrix().getBuffer());
        assertFalse(camera.areIntrinsicParametersAvailable());
        assertFalse(camera.isCameraRotationAvailable());
        assertFalse(camera.isCameraCenterAvailable());

        final var result = new PinholeCamera();
        KeyframeType.PINHOLE_CAMERA.write(values, 0, result);
        assertArrayEquals(values, read(KeyframeType.PINHOLE_CAMERA, result), ERROR);
    }

    /**
     * Null values and results are rejected by all types.
     */
    @Test
    void read_whenValueIsNull_throwsIllegalArgumentException() {
        for (final var type : new KeyframeType<?>[]{KeyframeType.POINT_2D, KeyframeType.POINT_3D,
                KeyframeType.vector(1), KeyframeType.floatVector(1), KeyframeType.QUATERNION,
                KeyframeType.EUCLIDEAN_TRANSFORMATION_3D, KeyframeType.METRIC_TRANSFORMATION_3D,
                KeyframeType.PINHOLE_CAMERA}) {
            final var values = new double[type.getNumberOfComponents()];
            assertThrows(IllegalArgumentException.class, () -> type.read(null, values, 0));
            assertThrows(IllegalArgumentException.class, () -> type.write(values, 0, null));
        }
    }

    /**
     * Points at infinity are rejected.
     */
    @Test
    void read_whenPointIsAtInfinity_throwsIllegalArgumentException() {
        final var point2D = new HomogeneousPoint2D(1.0, 1.0, 0.0);
        final var point3D = new HomogeneousPoint3D(1.0, 1.0, 1.0, 0.0);
        final var values = new double[3];

        assertThrows(IllegalArgumentException.class, () -> KeyframeType.POINT_2D.read(point2D, values, 0));
        assertThrows(IllegalArgumentException.class, () -> KeyframeType.POINT_3D.read(point3D, values, 0));
    }

    /**
     * Zero quaternions are rejected.
     */
    @Test
    void read_whenQuaternionIsZero_throwsIllegalArgumentException() {
        final var zero = new Quaternion(0.0, 0.0, 0.0, 0.0);
        final var values = new double[7];
        final var transformation = new EuclideanTransformation3D(zero, new double[3]);

        assertThrows(IllegalArgumentException.class, () -> KeyframeType.QUATERNION.read(zero, values, 0));
        assertThrows(IllegalArgumentException.class,
                () -> KeyframeType.EUCLIDEAN_TRANSFORMATION_3D.read(transformation, values, 0));
    }

    /**
     * A camera that cannot be decomposed is rejected.
     *
     * @throws Exception never expected.
     */
    @Test
    void read_whenCameraCannotBeDecomposed_throwsIllegalArgumentException() throws Exception {
        final var matrix = new Matrix(3, 4);
        matrix.setElementAt(0, 0, 1.0);
        matrix.setElementAt(1, 1, 1.0);
        matrix.setElementAt(2, 3, 1.0);
        final var affine = new PinholeCamera(matrix);
        final var values = new double[12];

        assertThrows(IllegalArgumentException.class, () -> KeyframeType.PINHOLE_CAMERA.read(affine, values, 0));
    }

    /**
     * A metric transformation cannot be used with the euclidean type, so that its scale is not lost.
     */
    @Test
    void read_whenEuclideanTypeReceivesMetricTransformation_throwsIllegalArgumentException() {
        final var metric = new MetricTransformation3D(2.0);
        final var values = new double[7];

        assertThrows(IllegalArgumentException.class,
                () -> KeyframeType.EUCLIDEAN_TRANSFORMATION_3D.read(metric, values, 0));
        assertThrows(IllegalArgumentException.class,
                () -> KeyframeType.EUCLIDEAN_TRANSFORMATION_3D.write(values, 0, metric));
        assertEquals(2.0, metric.getScale());
    }

    /**
     * Vectors of a length different from the one of the type are rejected.
     */
    @Test
    void read_whenVectorHasWrongLength_throwsIllegalArgumentException() {
        final var type = KeyframeType.vector(2);
        final var floatType = KeyframeType.floatVector(2);
        final var values = new double[3];

        assertThrows(IllegalArgumentException.class, () -> type.read(new double[3], values, 0));
        assertThrows(IllegalArgumentException.class, () -> type.write(values, 0, new double[1]));
        assertThrows(IllegalArgumentException.class, () -> floatType.read(new float[1], values, 0));
        assertThrows(IllegalArgumentException.class, () -> floatType.write(values, 0, new float[3]));
    }

    /**
     * Vector types need at least one component.
     *
     * @param length invalid length.
     */
    @ParameterizedTest
    @ValueSource(ints = {0, -1})
    void vector_whenLengthIsSmallerThanOne_throwsIllegalArgumentException(final int length) {
        assertThrows(IllegalArgumentException.class, () -> KeyframeType.vector(length));
        assertThrows(IllegalArgumentException.class, () -> KeyframeType.floatVector(length));
    }

    /**
     * Asserts the number of components and rotation position of a type.
     *
     * @param components       expected number of components.
     * @param rotationPosition expected rotation position.
     * @param type             type.
     */
    private static void assertType(final int components, final int rotationPosition, final KeyframeType<?> type) {
        assertEquals(components, type.getNumberOfComponents());
        assertEquals(rotationPosition, type.getRotationPosition());
    }

    /**
     * Reads the components of a value, using a non-zero offset.
     *
     * @param type  type of the value.
     * @param value value.
     * @param <T>   type of the value.
     * @return the components.
     */
    private static <T> double[] read(final KeyframeType<T> type, final T value) {
        final var buffer = new double[OFFSET + type.getNumberOfComponents()];
        type.read(value, buffer, OFFSET);
        return Arrays.copyOfRange(buffer, OFFSET, buffer.length);
    }

    /**
     * Gets the rotation axis.
     *
     * @return the axis.
     */
    private static double[] axis() {
        return new double[]{0.0, 0.6, 0.8};
    }

    /**
     * Creates a rotation of the given class.
     *
     * @param type class of rotation.
     * @return the rotation.
     */
    private static Rotation3D rotation(final Rotation3DType type) {
        final var result = Rotation3D.create(type);
        result.setAxisAndRotation(axis(), THETA);
        return result;
    }
}
