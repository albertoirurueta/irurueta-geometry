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

import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.InverseDistortion;
import com.irurueta.geometry.distortion.RadialDistortion;

import java.util.ArrayList;

/**
 * Describes how the values of a {@link KeyframeTrack} are stored as a fixed number of components in a
 * {@code double} array, which is the layout of the tangents and control points of its cubic modes.
 * <p>
 * Instances are the constants of this class and the ones returned by {@link #vector(int)},
 * {@link #floatVector(int)}, {@link #distortion(Distortion)} and {@link #distortedPinholeCamera(Distortion)}; this
 * class cannot be extended. Instances are immutable, hence they can be shared by any number of threads.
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
     * Position of the rotation within the components of a camera, after the center.
     */
    private static final int CAMERA_ROTATION = 3;

    /**
     * Position of the intrinsic parameters within the components of a camera, after the rotation.
     */
    private static final int CAMERA_INTRINSICS = CAMERA_ROTATION + QUATERNION_COMPONENTS;

    /**
     * Number of components of a camera, including its five intrinsic parameters.
     */
    private static final int CAMERA_COMPONENTS = CAMERA_INTRINSICS + 5;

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
     * Gets the type of lens distortions having the model of a template.
     * <p>
     * Components are the parameters of the distortion, in the order of {@link Distortion#getParameters()}. For a
     * {@link RadialDistortion} they are followed by the x and y coordinates of the center (a null one being the
     * origin), the horizontal focal length, the vertical focal length and the skew. An {@link InverseDistortion} has
     * the components of the distortion that it wraps.
     * <p>
     * Values read and results written must have the concrete class, kind and number of parameters of the template,
     * and, for an inverse distortion, the wrapped distortion must have them too. The template is only used to create
     * the type: later changes to it have no effect.
     * <p>
     * The components of keyframes must be valid for the model. Interpolated values that are not (for instance a cubic
     * curve overshooting the range of the field of view model) make the evaluation throw
     * {@link IllegalArgumentException}, without modifying the result.
     * <p>
     * Evaluating a track creates no objects after the first call with a result for
     * {@link com.irurueta.geometry.distortion.NormalizedDistortion} instances, except for what a subclass needs to
     * refresh its own cached values. Every evaluation creates objects for a {@link RadialDistortion} and for
     * distortions not defined in this library. Results must not share their wrapped distortion or their parameters
     * with other objects, since they are modified.
     *
     * @param template distortion having the model of the values.
     * @return the type.
     * @throws IllegalArgumentException if template is null.
     */
    public static KeyframeType<Distortion> distortion(final Distortion template) {
        return new DistortionType(new DistortionModel(template));
    }

    /**
     * Gets the type of distorted pinhole cameras whose distortion has the model of a template.
     * <p>
     * Components are the 12 ones of {@link #PINHOLE_CAMERA}, in the same order, followed by the ones of
     * {@link #distortion(Distortion)}. Cameras and distortions follow the rules of those types. The camera and the
     * distortion of a result are written in place, hence they must not be shared with other objects.
     *
     * @param template distortion having the model of the distortions of the values.
     * @return the type.
     * @throws IllegalArgumentException if template is null.
     */
    public static KeyframeType<DistortedPinholeCamera> distortedPinholeCamera(final Distortion template) {
        return new DistortedCameraType(new DistortionModel(template));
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
     * Stores the components of a camera into an array. The camera is not modified.
     *
     * @param value  camera to be read.
     * @param result array where components are stored.
     * @param offset position of the first component in the array.
     * @throws IllegalArgumentException if the camera cannot be interpolated.
     */
    private static void readCamera(final PinholeCamera value, final double[] result, final int offset) {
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
            readQuaternion(rotation, result, offset + CAMERA_ROTATION);
            result[offset + CAMERA_INTRINSICS] = intrinsics.getHorizontalFocalLength();
            result[offset + CAMERA_INTRINSICS + 1] = intrinsics.getVerticalFocalLength();
            result[offset + CAMERA_INTRINSICS + 2] = intrinsics.getHorizontalPrincipalPoint();
            result[offset + CAMERA_INTRINSICS + 3] = intrinsics.getVerticalPrincipalPoint();
            result[offset + CAMERA_INTRINSICS + 4] = intrinsics.getSkewness();
        } catch (final NotAvailableException e) {
            throw new IllegalArgumentException(GeometryInterpolator.CAMERA_CANNOT_BE_DECOMPOSED, e);
        }
    }

    /**
     * Sets a camera from its components.
     *
     * @param values array containing the components.
     * @param offset position of the first component in the array.
     * @param result camera to be set.
     */
    private static void writeCamera(final double[] values, final int offset, final PinholeCamera result) {
        final var rotation = offset + CAMERA_ROTATION;
        final var intrinsics = offset + CAMERA_INTRINSICS;
        result.setParameters(values[intrinsics], values[intrinsics + 1], values[intrinsics + 2],
                values[intrinsics + 3], values[intrinsics + 4], values[rotation], values[rotation + 1],
                values[rotation + 2], values[rotation + 3], values[offset], values[offset + 1],
                values[offset + 2]);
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
         * Creates the type.
         */
        private CameraType() {
            super(CAMERA_COMPONENTS, CAMERA_ROTATION);
        }

        @Override
        void read(final PinholeCamera value, final double[] result, final int offset) {
            checkNotNull(value);
            readCamera(value, result, offset);
        }

        @Override
        void write(final double[] values, final int offset, final PinholeCamera result) {
            checkNotNull(result);
            writeCamera(values, offset, result);
        }
    }

    /**
     * Immutable description of the model of a distortion.
     */
    private static final class DistortionModel {

        /**
         * Number of components of a radial distortion besides its parameters: center, focal lengths and skew.
         */
        private static final int RADIAL_INTRINSIC_COMPONENTS = 5;

        /**
         * Concrete classes of the template and of the distortions that it wraps, from the outer one.
         */
        private final Class<?>[] classes;

        /**
         * Kind of the distortion.
         */
        private final DistortionKind kind;

        /**
         * Number of parameters of the distortion.
         */
        private final int numberOfParameters;

        /**
         * Number of components of the distortion.
         */
        private final int numberOfComponents;

        /**
         * Copy of the template, which is never modified: it is only copied to check components.
         */
        private final Distortion prototype;

        /**
         * Creates the description of a template.
         *
         * @param template distortion.
         * @throws IllegalArgumentException if template is null.
         */
        private DistortionModel(final Distortion template) {
            checkNotNull(template);
            final var chain = new ArrayList<Class<?>>();
            var current = template;
            while (current instanceof InverseDistortion inverse) {
                chain.add(current.getClass());
                current = inverse.getDistortion();
            }
            chain.add(current.getClass());
            classes = chain.toArray(new Class<?>[0]);
            kind = current.getKind();
            numberOfParameters = current.getNumberOfParameters();
            numberOfComponents = current instanceof RadialDistortion
                    ? numberOfParameters + RADIAL_INTRINSIC_COMPONENTS : numberOfParameters;
            prototype = template.copy();
        }

        /**
         * Gets the distortion holding the parameters of a distortion of this model.
         *
         * @param distortion distortion.
         * @return the distortion itself, or the one wrapped by its inverses.
         * @throws IllegalArgumentException if the distortion is null or does not have this model.
         */
        private Distortion unwrap(final Distortion distortion) {
            checkNotNull(distortion);
            var current = distortion;
            for (var i = 0; i < classes.length; i++) {
                if (current.getClass() != classes[i]) {
                    throw new IllegalArgumentException("wrong class of distortion");
                }
                if (i < classes.length - 1) {
                    current = ((InverseDistortion) current).getDistortion();
                }
            }
            if (current.getKind() != kind || current.getNumberOfParameters() != numberOfParameters) {
                throw new IllegalArgumentException("wrong kind or number of parameters of distortion");
            }
            return current;
        }

        /**
         * Stores the components of a distortion into an array.
         *
         * @param value  distortion.
         * @param result array where components are stored.
         * @param offset position of the first component in the array.
         * @throws IllegalArgumentException if the distortion does not have this model.
         */
        private void read(final Distortion value, final double[] result, final int offset) {
            final var distortion = unwrap(value);
            distortion.parameters(result, offset);
            if (distortion instanceof RadialDistortion radial) {
                final var center = radial.getCenter();
                final var position = offset + numberOfParameters;
                result[position] = center != null ? center.getInhomX() : 0.0;
                result[position + 1] = center != null ? center.getInhomY() : 0.0;
                result[position + 2] = radial.getHorizontalFocalLength();
                result[position + 3] = radial.getVerticalFocalLength();
                result[position + 4] = radial.getSkew();
            }
        }

        /**
         * Sets a distortion from its components.
         *
         * @param values array containing the components.
         * @param offset position of the first component in the array.
         * @param result distortion to be set.
         * @throws IllegalArgumentException if the distortion does not have this model or the components are not valid
         *                                  for it (the distortion is not modified).
         */
        private void write(final double[] values, final int offset, final Distortion result) {
            apply(values, offset, unwrap(result));
        }

        /**
         * Checks that components are valid for the model, by setting them into a copy of the template.
         *
         * @param values array containing the components.
         * @param offset position of the first component in the array.
         * @throws IllegalArgumentException if the components are not valid.
         */
        private void validate(final double[] values, final int offset) {
            var distortion = prototype.copy();
            while (distortion instanceof InverseDistortion inverse) {
                distortion = inverse.getDistortion();
            }
            apply(values, offset, distortion);
        }

        /**
         * Sets the components into a distortion that holds its own parameters.
         *
         * @param values     array containing the components.
         * @param offset     position of the first component in the array.
         * @param distortion distortion to be set.
         * @throws IllegalArgumentException if the components are not valid (the distortion is not modified).
         */
        private void apply(final double[] values, final int offset, final Distortion distortion) {
            if (distortion instanceof RadialDistortion radial) {
                // intrinsic parameters are set first, since they are the ones that can be rejected
                final var position = offset + numberOfParameters;
                GeometryInterpolator.setRadialIntrinsics(radial, values[position], values[position + 1],
                        values[position + 2], values[position + 3], values[position + 4]);
            }
            distortion.setParameters(values, offset);
        }
    }

    /**
     * Type of distortions.
     */
    private static final class DistortionType extends KeyframeType<Distortion> {

        /**
         * Model of the distortions.
         */
        private final DistortionModel model;

        /**
         * Creates the type.
         *
         * @param model model of the distortions.
         */
        private DistortionType(final DistortionModel model) {
            super(model.numberOfComponents, -1);
            this.model = model;
        }

        @Override
        void read(final Distortion value, final double[] result, final int offset) {
            model.read(value, result, offset);
        }

        @Override
        void write(final double[] values, final int offset, final Distortion result) {
            model.write(values, offset, result);
        }

        @Override
        void check(final double[] values, final int offset) {
            super.check(values, offset);
            model.validate(values, offset);
        }
    }

    /**
     * Type of distorted pinhole cameras.
     */
    private static final class DistortedCameraType extends KeyframeType<DistortedPinholeCamera> {

        /**
         * Model of the distortions.
         */
        private final DistortionModel model;

        /**
         * Creates the type.
         *
         * @param model model of the distortions.
         */
        private DistortedCameraType(final DistortionModel model) {
            super(CAMERA_COMPONENTS + model.numberOfComponents, CAMERA_ROTATION);
            this.model = model;
        }

        @Override
        void read(final DistortedPinholeCamera value, final double[] result, final int offset) {
            checkNotNull(value);
            model.read(value.getDistortion(), result, offset + CAMERA_COMPONENTS);
            readCamera(value.getCamera(), result, offset);
        }

        @Override
        void write(final double[] values, final int offset, final DistortedPinholeCamera result) {
            checkNotNull(result);
            // the distortion is written first, since it is the only part that can be rejected
            model.write(values, offset + CAMERA_COMPONENTS, result.getDistortion());
            writeCamera(values, offset, result.getCamera());
        }

        @Override
        void check(final double[] values, final int offset) {
            super.check(values, offset);
            model.validate(values, offset + CAMERA_COMPONENTS);
        }
    }
}
