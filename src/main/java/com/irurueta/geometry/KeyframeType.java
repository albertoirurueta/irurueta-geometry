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

/**
 * Describes how the values of a {@link KeyframeTrack} are stored as a fixed number of components in a
 * {@code double} array, which is the layout of the tangents and control points of its cubic modes.
 * <p>
 * Instances are the constants of this class and the ones returned by {@link #vector(int)} and
 * {@link #floatVector(int)}; this class cannot be extended. Instances are immutable, hence they can be shared by any
 * number of threads.
 * <p>
 * Rotations are stored as quaternions (a, b, c, d), with the scalar part first, whatever the class of the rotation
 * of the value. Note that glTF stores the scalar part last, hence its values must be reordered.
 *
 * @param <T> type of the values.
 */
public abstract class KeyframeType<T> {

    /**
     * 2D points in inhomogeneous coordinates. Components: (x, y).
     * <p>
     * Points at infinity and points with coordinates that are not finite are not valid.
     */
    public static final KeyframeType<Point2D> POINT_2D = new Point2DType();

    /**
     * 3D points in inhomogeneous coordinates. Components: (x, y, z).
     * <p>
     * Points at infinity and points with coordinates that are not finite are not valid.
     */
    public static final KeyframeType<Point3D> POINT_3D = new Point3DType();

    /**
     * Rotations as quaternions. Components: (a, b, c, d), with the scalar part first. Note that glTF stores the
     * scalar part last.
     * <p>
     * Quaternions whose norm is zero or not finite are not valid. Interpolated rotations are unit quaternions.
     */
    public static final KeyframeType<Quaternion> QUATERNION = new QuaternionType();

    /**
     * Euclidean transformations. Components: translation (x, y, z) followed by the rotation quaternion
     * (a, b, c, d).
     * <p>
     * {@link MetricTransformation3D} instances are not valid, so that a scale is never lost silently. The rotation of
     * an interpolated transformation is a {@link Quaternion}: a result having a rotation of another class receives a
     * new quaternion, which is reused afterwards. Results must not share their rotation or translation array with
     * other objects, since they are modified.
     */
    public static final KeyframeType<EuclideanTransformation3D> EUCLIDEAN_TRANSFORMATION_3D =
            new TransformationType<>(false);

    /**
     * Metric transformations. Components: translation (x, y, z), followed by the rotation quaternion (a, b, c, d)
     * and the scale.
     * <p>
     * The rotation of an interpolated transformation is a {@link Quaternion}: a result having a rotation of another
     * class receives a new quaternion, which is reused afterwards. Results must not share their rotation or
     * translation array with other objects, since they are modified.
     */
    public static final KeyframeType<MetricTransformation3D> METRIC_TRANSFORMATION_3D =
            new TransformationType<>(true);

    /**
     * Pinhole cameras. Components: camera center (x, y, z), rotation quaternion (a, b, c, d), horizontal focal
     * length, vertical focal length, horizontal principal point, vertical principal point and skewness.
     * <p>
     * Cameras that cannot be decomposed, have their center at infinity or have parameters that are not finite are
     * not valid. Interpolated cameras have positive sign, and their parameters are available without decomposing
     * them; those instances belong to the camera and are overwritten by the next evaluation.
     */
    public static final KeyframeType<PinholeCamera> PINHOLE_CAMERA = new CameraType();

    /**
     * Message of the exception thrown when a value or a result is null.
     */
    private static final String VALUE_MUST_NOT_BE_NULL = "value must not be null";

    /**
     * Message of the exception thrown for vectors of a wrong length.
     */
    private static final String WRONG_VECTOR_LENGTH = "vector has a wrong length";

    /**
     * Number of components of a quaternion.
     */
    private static final int QUATERNION_COMPONENTS = Quaternion.N_PARAMS;

    /**
     * Number of components of each value.
     */
    private final int numberOfComponents;

    /**
     * Position of the rotation within the components, or -1 if there is no rotation.
     */
    private final int rotationPosition;

    /**
     * Creates a type.
     *
     * @param numberOfComponents number of components of each value.
     * @param rotationPosition   position of the rotation within the components, or -1 if there is no rotation.
     */
    KeyframeType(final int numberOfComponents, final int rotationPosition) {
        this.numberOfComponents = numberOfComponents;
        this.rotationPosition = rotationPosition;
    }

    /**
     * Gets the type of vectors stored in {@code double} arrays of a given length, whose components are interpolated
     * independently.
     *
     * @param length length of the vectors.
     * @return the type.
     * @throws IllegalArgumentException if length is smaller than 1.
     */
    public static KeyframeType<double[]> vector(final int length) {
        checkLength(length);
        return new VectorType(length);
    }

    /**
     * Gets the type of vectors stored in {@code float} arrays of a given length, whose components are interpolated
     * independently. Values are computed in double precision.
     *
     * @param length length of the vectors.
     * @return the type.
     * @throws IllegalArgumentException if length is smaller than 1.
     */
    public static KeyframeType<float[]> floatVector(final int length) {
        checkLength(length);
        return new FloatVectorType(length);
    }

    /**
     * Gets the number of components of each value.
     *
     * @return the number of components.
     */
    public int getNumberOfComponents() {
        return numberOfComponents;
    }

    /**
     * Gets the position of the rotation quaternion within the components.
     *
     * @return the position, or -1 if values have no rotation.
     */
    int getRotationPosition() {
        return rotationPosition;
    }

    /**
     * Stores the components of a value into an array. The value is not modified.
     *
     * @param value  value to be read.
     * @param result array where components are stored.
     * @param offset position of the first component in the array.
     * @throws IllegalArgumentException if the value is null or cannot be interpolated.
     */
    abstract void read(T value, double[] result, int offset);

    /**
     * Sets a value from its components. No objects are created after the first call with a result.
     *
     * @param values array containing the components, whose rotation is a unit quaternion.
     * @param offset position of the first component in the array.
     * @param result value to be set.
     * @throws IllegalArgumentException if the result is null or cannot receive values of this type.
     */
    abstract void write(double[] values, int offset, T result);

    /**
     * Checks that components can be interpolated: all of them must be finite and the rotation, if any, must have a
     * norm greater than zero.
     *
     * @param values array containing the components.
     * @param offset position of the first component in the array.
     * @throws IllegalArgumentException if the components are not valid.
     */
    void check(final double[] values, final int offset) {
        for (var i = offset; i < offset + numberOfComponents; i++) {
            if (!Double.isFinite(values[i])) {
                throw new IllegalArgumentException("components must be finite");
            }
        }
        if (rotationPosition >= 0) {
            final var start = offset + rotationPosition;
            GeometryInterpolator.checkQuaternionNorm(values[start], values[start + 1], values[start + 2],
                    values[start + 3]);
        }
    }

    /**
     * Checks that a value or result is not null.
     *
     * @param value value to be checked.
     * @throws IllegalArgumentException if it is null.
     */
    private static void checkNotNull(final Object value) {
        if (value == null) {
            throw new IllegalArgumentException(VALUE_MUST_NOT_BE_NULL);
        }
    }

    /**
     * Checks the length of a vector type.
     *
     * @param length length of the vectors.
     * @throws IllegalArgumentException if length is smaller than 1.
     */
    private static void checkLength(final int length) {
        if (length < 1) {
            throw new IllegalArgumentException("length must be at least 1");
        }
    }

    /**
     * Stores a quaternion into an array.
     *
     * @param q      quaternion to be stored.
     * @param result array where components are stored.
     * @param offset position of the first component in the array.
     */
    private static void readQuaternion(final Quaternion q, final double[] result, final int offset) {
        result[offset] = q.getA();
        result[offset + 1] = q.getB();
        result[offset + 2] = q.getC();
        result[offset + 3] = q.getD();
    }

    /**
     * Sets a quaternion from the components stored in an array.
     *
     * @param values array containing the components.
     * @param offset position of the first component in the array.
     * @param result quaternion to be set.
     */
    private static void writeQuaternion(final double[] values, final int offset, final Quaternion result) {
        result.setA(values[offset]);
        result.setB(values[offset + 1]);
        result.setC(values[offset + 2]);
        result.setD(values[offset + 3]);
    }

    /**
     * Type of 2D points.
     */
    private static final class Point2DType extends KeyframeType<Point2D> {

        /**
         * Creates the type.
         */
        private Point2DType() {
            super(Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH, -1);
        }

        @Override
        void read(final Point2D value, final double[] result, final int offset) {
            checkNotNull(value);
            GeometryInterpolator.checkPoint(value);
            result[offset] = value.getInhomX();
            result[offset + 1] = value.getInhomY();
        }

        @Override
        void write(final double[] values, final int offset, final Point2D result) {
            checkNotNull(result);
            result.setInhomogeneousCoordinates(values[offset], values[offset + 1]);
        }
    }

    /**
     * Type of 3D points.
     */
    private static final class Point3DType extends KeyframeType<Point3D> {

        /**
         * Creates the type.
         */
        private Point3DType() {
            super(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH, -1);
        }

        @Override
        void read(final Point3D value, final double[] result, final int offset) {
            checkNotNull(value);
            GeometryInterpolator.checkPoint(value);
            result[offset] = value.getInhomX();
            result[offset + 1] = value.getInhomY();
            result[offset + 2] = value.getInhomZ();
        }

        @Override
        void write(final double[] values, final int offset, final Point3D result) {
            checkNotNull(result);
            result.setInhomogeneousCoordinates(values[offset], values[offset + 1], values[offset + 2]);
        }
    }

    /**
     * Type of vectors stored in double arrays.
     */
    private static final class VectorType extends KeyframeType<double[]> {

        /**
         * Creates the type.
         *
         * @param length length of the vectors.
         */
        private VectorType(final int length) {
            super(length, -1);
        }

        @Override
        void read(final double[] value, final double[] result, final int offset) {
            checkVector(value);
            System.arraycopy(value, 0, result, offset, value.length);
        }

        @Override
        void write(final double[] values, final int offset, final double[] result) {
            checkVector(result);
            System.arraycopy(values, offset, result, 0, result.length);
        }

        @Override
        void check(final double[] values, final int offset) {
            // components of vectors are not restricted
        }

        /**
         * Checks a vector.
         *
         * @param vector vector to be checked.
         * @throws IllegalArgumentException if the vector is null or has a wrong length.
         */
        private void checkVector(final double[] vector) {
            checkNotNull(vector);
            if (vector.length != getNumberOfComponents()) {
                throw new IllegalArgumentException(WRONG_VECTOR_LENGTH);
            }
        }
    }

    /**
     * Type of vectors stored in float arrays.
     */
    private static final class FloatVectorType extends KeyframeType<float[]> {

        /**
         * Creates the type.
         *
         * @param length length of the vectors.
         */
        private FloatVectorType(final int length) {
            super(length, -1);
        }

        @Override
        void read(final float[] value, final double[] result, final int offset) {
            checkVector(value);
            for (var i = 0; i < value.length; i++) {
                result[offset + i] = value[i];
            }
        }

        @Override
        void write(final double[] values, final int offset, final float[] result) {
            checkVector(result);
            for (var i = 0; i < result.length; i++) {
                result[i] = (float) values[offset + i];
            }
        }

        @Override
        void check(final double[] values, final int offset) {
            // components of vectors are not restricted
        }

        /**
         * Checks a vector.
         *
         * @param vector vector to be checked.
         * @throws IllegalArgumentException if the vector is null or has a wrong length.
         */
        private void checkVector(final float[] vector) {
            checkNotNull(vector);
            if (vector.length != getNumberOfComponents()) {
                throw new IllegalArgumentException(WRONG_VECTOR_LENGTH);
            }
        }
    }

    /**
     * Type of quaternions.
     */
    private static final class QuaternionType extends KeyframeType<Quaternion> {

        /**
         * Creates the type.
         */
        private QuaternionType() {
            super(QUATERNION_COMPONENTS, 0);
        }

        @Override
        void read(final Quaternion value, final double[] result, final int offset) {
            checkNotNull(value);
            GeometryInterpolator.checkQuaternion(value);
            readQuaternion(value, result, offset);
        }

        @Override
        void write(final double[] values, final int offset, final Quaternion result) {
            checkNotNull(result);
            writeQuaternion(values, offset, result);
        }
    }

    /**
     * Type of euclidean or metric transformations.
     *
     * @param <S> class of transformation.
     */
    private static final class TransformationType<S extends EuclideanTransformation3D> extends KeyframeType<S> {

        /**
         * Position of the rotation, after the translation.
         */
        private static final int ROTATION = 3;

        /**
         * Position of the scale, after the rotation.
         */
        private static final int SCALE = ROTATION + QUATERNION_COMPONENTS;

        /**
         * True if values are metric transformations.
         */
        private final boolean metric;

        /**
         * Creates the type.
         *
         * @param metric true if values are metric transformations.
         */
        private TransformationType(final boolean metric) {
            super(metric ? SCALE + 1 : SCALE, ROTATION);
            this.metric = metric;
        }

        @Override
        void read(final S value, final double[] result, final int offset) {
            checkTransformation(value);
            final var rotation = GeometryInterpolator.toQuaternion(value.getRotation());
            GeometryInterpolator.checkQuaternion(rotation);

            final var translation = value.getTranslation();
            System.arraycopy(translation, 0, result, offset, ROTATION);
            readQuaternion(rotation, result, offset + ROTATION);
            if (metric) {
                result[offset + SCALE] = ((MetricTransformation3D) value).getScale();
            }
        }

        @Override
        void write(final double[] values, final int offset, final S result) {
            checkTransformation(result);

            if (result.getRotation() instanceof Quaternion rotation) {
                writeQuaternion(values, offset + ROTATION, rotation);
            } else {
                final var rotation = new Quaternion();
                writeQuaternion(values, offset + ROTATION, rotation);
                result.setRotation(rotation);
            }
            result.setTranslation(values[offset], values[offset + 1], values[offset + 2]);
            if (metric) {
                ((MetricTransformation3D) result).setScale(values[offset + SCALE]);
            }
        }

        /**
         * Checks that a transformation is of the class of this type.
         *
         * @param transformation transformation to be checked.
         * @throws IllegalArgumentException if it is null, or metric when this type is euclidean or vice versa.
         */
        private void checkTransformation(final S transformation) {
            checkNotNull(transformation);
            if (transformation instanceof MetricTransformation3D != metric) {
                throw new IllegalArgumentException("wrong class of transformation");
            }
        }
    }

    /**
     * Type of pinhole cameras.
     */
    private static final class CameraType extends KeyframeType<PinholeCamera> {

        /**
         * Position of the rotation, after the center.
         */
        private static final int ROTATION = 3;

        /**
         * Position of the intrinsic parameters, after the rotation.
         */
        private static final int INTRINSICS = ROTATION + QUATERNION_COMPONENTS;

        /**
         * Number of intrinsic parameters.
         */
        private static final int INTRINSIC_COMPONENTS = 5;

        /**
         * Creates the type.
         */
        private CameraType() {
            super(INTRINSICS + INTRINSIC_COMPONENTS, ROTATION);
        }

        @Override
        void read(final PinholeCamera value, final double[] result, final int offset) {
            checkNotNull(value);
            final var camera = GeometryInterpolator.toDecomposed(value, new PinholeCamera());
            try {
                final var rotation = GeometryInterpolator.toQuaternion(camera.getCameraRotation());
                final var intrinsics = camera.getIntrinsicParameters();
                final var center = camera.getCameraCenter();
                GeometryInterpolator.checkQuaternion(rotation);
                GeometryInterpolator.checkPoint(center);
                GeometryInterpolator.checkIntrinsicParameters(intrinsics);

                result[offset] = center.getInhomX();
                result[offset + 1] = center.getInhomY();
                result[offset + 2] = center.getInhomZ();
                readQuaternion(rotation, result, offset + ROTATION);
                result[offset + INTRINSICS] = intrinsics.getHorizontalFocalLength();
                result[offset + INTRINSICS + 1] = intrinsics.getVerticalFocalLength();
                result[offset + INTRINSICS + 2] = intrinsics.getHorizontalPrincipalPoint();
                result[offset + INTRINSICS + 3] = intrinsics.getVerticalPrincipalPoint();
                result[offset + INTRINSICS + 4] = intrinsics.getSkewness();
            } catch (final NotAvailableException e) {
                throw new IllegalArgumentException(GeometryInterpolator.CAMERA_CANNOT_BE_DECOMPOSED, e);
            }
        }

        @Override
        void write(final double[] values, final int offset, final PinholeCamera result) {
            checkNotNull(result);
            final var rotation = offset + ROTATION;
            final var intrinsics = offset + INTRINSICS;
            result.setParameters(values[intrinsics], values[intrinsics + 1], values[intrinsics + 2],
                    values[intrinsics + 3], values[intrinsics + 4], values[rotation], values[rotation + 1],
                    values[rotation + 2], values[rotation + 3], values[offset], values[offset + 1],
                    values[offset + 2]);
        }
    }
}
