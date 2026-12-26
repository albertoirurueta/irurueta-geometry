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

import com.irurueta.algebra.WrongSizeException;

/**
 * Interpolates between two geometric values, writing the result into an instance given by the caller.
 * <p>
 * The interpolation factor {@code t} must be between 0.0 and 1.0, both included: 0.0 gives the first value and 1.0
 * the second one. Points, vectors, translations and scales are interpolated linearly as {@code (1 - t) * a + t * b},
 * and rotations are interpolated spherically (slerp) through the shortest path.
 * <p>
 * All arguments are validated before anything is written, so the result is not modified when an exception is thrown.
 * Arguments are only read, unless they are also the instance receiving the result. The result can be one of the
 * arguments.
 * <p>
 * No objects are created when rotations are {@link Quaternion} instances (other rotations are converted into
 * temporary quaternions) and cameras are already decomposed, except for the exceptions thrown for invalid arguments,
 * and for the instances that are created once in a result that cannot receive values in place.
 * <p>
 * This class has no state: several threads can share the arguments as long as no thread modifies them, and each one
 * uses its own result instance. Result instances cannot be shared between threads.
 */
public final class GeometryInterpolator {

    /**
     * Message of the exception thrown for cameras that cannot be decomposed.
     */
    static final String CAMERA_CANNOT_BE_DECOMPOSED = "camera cannot be decomposed";

    /**
     * Message of the exception thrown for points that are not finite.
     */
    private static final String POINTS_MUST_BE_FINITE = "points must be finite";

    /**
     * Prevents instantiation of this utility class.
     */
    private GeometryInterpolator() {
    }

    /**
     * Interpolates two 2D points in inhomogeneous coordinates. Any class of point can be used in any argument.
     *
     * @param a      first point.
     * @param b      second point.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated point is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, or if any
     *                                  point is at infinity or does not have finite coordinates.
     */
    public static void interpolate(final Point2D a, final Point2D b, final double t, final Point2D result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        checkPoint(a);
        checkPoint(b);

        // read all values before writing the result, which can be one of the arguments
        final var x = lerp(a.getInhomX(), b.getInhomX(), t);
        final var y = lerp(a.getInhomY(), b.getInhomY(), t);
        result.setInhomogeneousCoordinates(x, y);
    }

    /**
     * Interpolates two 3D points in inhomogeneous coordinates. Any class of point can be used in any argument.
     *
     * @param a      first point.
     * @param b      second point.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated point is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, or if any
     *                                  point is at infinity or does not have finite coordinates.
     */
    public static void interpolate(final Point3D a, final Point3D b, final double t, final Point3D result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        checkPoint(a);
        checkPoint(b);

        // read all values before writing the result, which can be one of the arguments
        final var x = lerp(a.getInhomX(), b.getInhomX(), t);
        final var y = lerp(a.getInhomY(), b.getInhomY(), t);
        final var z = lerp(a.getInhomZ(), b.getInhomZ(), t);
        result.setInhomogeneousCoordinates(x, y, z);
    }

    /**
     * Interpolates two vectors component by component.
     *
     * @param a      first vector.
     * @param b      second vector.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result array where the interpolated vector is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, or if the
     *                                  three arrays do not have the same length.
     */
    public static void interpolate(final double[] a, final double[] b, final double t, final double[] result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        checkSameLength(a.length, b.length, result.length);

        for (var i = 0; i < result.length; i++) {
            result[i] = lerp(a[i], b[i], t);
        }
    }

    /**
     * Interpolates two vectors stored in ranges of arrays, component by component.
     * <p>
     * The result range can be exactly the range of one of the arguments, but it cannot partially overlap it.
     *
     * @param a            array containing the first vector.
     * @param aOffset      position of the first vector.
     * @param b            array containing the second vector.
     * @param bOffset      position of the second vector.
     * @param count        number of components of each vector.
     * @param t            interpolation factor, between 0.0 and 1.0.
     * @param result       array where the interpolated vector is stored.
     * @param resultOffset position of the interpolated vector.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, if count or
     *                                  any offset is negative, if any range exceeds its array, or if the result range
     *                                  partially overlaps the range of an argument.
     */
    // arrays are compared by identity to detect overlapping ranges
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    public static void interpolate(final double[] a, final int aOffset, final double[] b, final int bOffset,
                                   final int count, final double t, final double[] result, final int resultOffset) {
        checkNotNull(a, b, result);
        checkFactor(t);
        checkRange(aOffset, count, a.length);
        checkRange(bOffset, count, b.length);
        checkRange(resultOffset, count, result.length);
        checkOverlap(a == result, aOffset, resultOffset, count);
        checkOverlap(b == result, bOffset, resultOffset, count);

        for (var i = 0; i < count; i++) {
            result[resultOffset + i] = lerp(a[aOffset + i], b[bOffset + i], t);
        }
    }

    /**
     * Interpolates two vectors component by component. Values are computed in double precision.
     *
     * @param a      first vector.
     * @param b      second vector.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result array where the interpolated vector is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, or if the
     *                                  three arrays do not have the same length.
     */
    public static void interpolate(final float[] a, final float[] b, final double t, final float[] result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        checkSameLength(a.length, b.length, result.length);

        for (var i = 0; i < result.length; i++) {
            result[i] = (float) lerp(a[i], b[i], t);
        }
    }

    /**
     * Interpolates two vectors stored in ranges of arrays, component by component. Values are computed in double
     * precision.
     * <p>
     * The result range can be exactly the range of one of the arguments, but it cannot partially overlap it.
     *
     * @param a            array containing the first vector.
     * @param aOffset      position of the first vector.
     * @param b            array containing the second vector.
     * @param bOffset      position of the second vector.
     * @param count        number of components of each vector.
     * @param t            interpolation factor, between 0.0 and 1.0.
     * @param result       array where the interpolated vector is stored.
     * @param resultOffset position of the interpolated vector.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, if count or
     *                                  any offset is negative, if any range exceeds its array, or if the result range
     *                                  partially overlaps the range of an argument.
     */
    // arrays are compared by identity to detect overlapping ranges
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    public static void interpolate(final float[] a, final int aOffset, final float[] b, final int bOffset,
                                   final int count, final double t, final float[] result, final int resultOffset) {
        checkNotNull(a, b, result);
        checkFactor(t);
        checkRange(aOffset, count, a.length);
        checkRange(bOffset, count, b.length);
        checkRange(resultOffset, count, result.length);
        checkOverlap(a == result, aOffset, resultOffset, count);
        checkOverlap(b == result, bOffset, resultOffset, count);

        for (var i = 0; i < count; i++) {
            result[resultOffset + i] = (float) lerp(a[aOffset + i], b[bOffset + i], t);
        }
    }

    /**
     * Interpolates two rotations expressed as quaternions, using slerp through the shortest path. Quaternions do not
     * need to be unit, and the result is a unit quaternion.
     *
     * @param a      first rotation.
     * @param b      second rotation.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated rotation is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, or if the
     *                                  norm of any quaternion is zero or not finite.
     * @see Quaternion#slerp(Quaternion, Quaternion, double, Quaternion)
     */
    public static void interpolate(final Quaternion a, final Quaternion b, final double t, final Quaternion result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        checkQuaternion(a);
        checkQuaternion(b);

        Quaternion.slerp(a, b, t, result);
    }

    /**
     * Interpolates two euclidean transformations: translations are interpolated linearly, rotations spherically
     * through the shortest path, and, when the three transformations are {@link MetricTransformation3D} instances,
     * scales are interpolated linearly.
     * <p>
     * The rotation of the result is a {@link Quaternion}. It is written in place when the result already has a
     * quaternion that is not used by any argument other than the result itself. Otherwise, a new quaternion is set
     * into the result, so that following calls create no objects.
     * <p>
     * The translation is written into the array of the result. The result must not share its rotation or its
     * translation array with other objects, since they are modified.
     *
     * @param a      first transformation.
     * @param b      second transformation.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated transformation is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, if only some
     *                                  of the three transformations are metric, or if the norm of any quaternion is
     *                                  zero or not finite.
     */
    // instances are compared by identity to know whether they are shared
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    public static void interpolate(final EuclideanTransformation3D a, final EuclideanTransformation3D b,
                                   final double t, final EuclideanTransformation3D result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        final var metric = a instanceof MetricTransformation3D;
        if (b instanceof MetricTransformation3D != metric || result instanceof MetricTransformation3D != metric) {
            throw new IllegalArgumentException("all transformations must be metric, or none of them");
        }

        final var rotationA = toQuaternion(a.getRotation());
        final var rotationB = toQuaternion(b.getRotation());
        checkQuaternion(rotationA);
        checkQuaternion(rotationB);

        // read all values before writing the result, which can be one of the arguments
        final var translationA = a.getTranslation();
        final var translationB = b.getTranslation();
        final var x = lerp(translationA[0], translationB[0], t);
        final var y = lerp(translationA[1], translationB[1], t);
        final var z = lerp(translationA[2], translationB[2], t);
        final var scale = metric
                ? lerp(((MetricTransformation3D) a).getScale(), ((MetricTransformation3D) b).getScale(), t) : 0.0;

        final var rotation = result.getRotation();
        if (rotation instanceof Quaternion target && (result == a || rotation != a.getRotation())
                && (result == b || rotation != b.getRotation())) {
            Quaternion.slerp(rotationA, rotationB, t, target);
        } else {
            final var target = new Quaternion();
            Quaternion.slerp(rotationA, rotationB, t, target);
            result.setRotation(target);
        }

        result.setTranslation(x, y, z);
        if (metric) {
            ((MetricTransformation3D) result).setScale(scale);
        }
    }

    /**
     * Interpolates two metric transformations: translations and scales are interpolated linearly, and rotations
     * spherically through the shortest path.
     *
     * @param a      first transformation.
     * @param b      second transformation.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated transformation is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, or if the
     *                                  norm of any quaternion is zero or not finite.
     * @see #interpolate(EuclideanTransformation3D, EuclideanTransformation3D, double, EuclideanTransformation3D)
     */
    public static void interpolate(final MetricTransformation3D a, final MetricTransformation3D b, final double t,
                                   final MetricTransformation3D result) {
        interpolate((EuclideanTransformation3D) a, (EuclideanTransformation3D) b, t,
                (EuclideanTransformation3D) result);
    }

    /**
     * Interpolates two pinhole cameras: the camera center, the focal lengths, the principal point and the skewness
     * are interpolated linearly, and the rotation spherically through the shortest path.
     * <p>
     * The result has positive sign, i.e. its matrix is {@code +K [R | -R C]}, whatever the sign of the matrices of
     * the arguments. Its intrinsic parameters, rotation (a {@link Quaternion}) and center are available without
     * calling {@link PinholeCamera#decompose()}. Those instances belong to the result, and they are overwritten by
     * the next call, hence they must be copied if they are kept or provided to other cameras.
     * <p>
     * The cached parameters of the arguments are used when all of them are available and they correspond to the
     * camera matrix. Otherwise (a camera not decomposed, or whose matrix was modified afterwards) a copy of the
     * camera is decomposed, without modifying the argument. No objects are created after the first call with a
     * result, when the cached parameters of both arguments can be used and their rotations are quaternions.
     * <p>
     * The result must not be shared between threads. Arguments can be shared as long as no thread modifies them.
     *
     * @param a      first camera.
     * @param b      second camera.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated camera is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, or if any
     *                                  camera cannot be decomposed, has its center at infinity, or has parameters that
     *                                  are not finite.
     */
    public static void interpolate(final PinholeCamera a, final PinholeCamera b, final double t,
                                   final PinholeCamera result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        final var first = toDecomposed(a, result);
        final var second = toDecomposed(b, result);

        try {
            final var rotationA = toQuaternion(first.getCameraRotation());
            final var rotationB = toQuaternion(second.getCameraRotation());
            final var intrinsicsA = first.getIntrinsicParameters();
            final var intrinsicsB = second.getIntrinsicParameters();
            final var centerA = first.getCameraCenter();
            final var centerB = second.getCameraCenter();
            checkQuaternion(rotationA);
            checkQuaternion(rotationB);
            checkPoint(centerA);
            checkPoint(centerB);
            checkIntrinsicParameters(intrinsicsA);
            checkIntrinsicParameters(intrinsicsB);

            // read all values before writing the result, which can be one of the arguments
            final var horizontalFocalLength = lerp(intrinsicsA.getHorizontalFocalLength(),
                    intrinsicsB.getHorizontalFocalLength(), t);
            final var verticalFocalLength = lerp(intrinsicsA.getVerticalFocalLength(),
                    intrinsicsB.getVerticalFocalLength(), t);
            final var horizontalPrincipalPoint = lerp(intrinsicsA.getHorizontalPrincipalPoint(),
                    intrinsicsB.getHorizontalPrincipalPoint(), t);
            final var verticalPrincipalPoint = lerp(intrinsicsA.getVerticalPrincipalPoint(),
                    intrinsicsB.getVerticalPrincipalPoint(), t);
            final var skewness = lerp(intrinsicsA.getSkewness(), intrinsicsB.getSkewness(), t);
            final var x = lerp(centerA.getInhomX(), centerB.getInhomX(), t);
            final var y = lerp(centerA.getInhomY(), centerB.getInhomY(), t);
            final var z = lerp(centerA.getInhomZ(), centerB.getInhomZ(), t);

            final var rotation = result.getOwnedRotation();
            Quaternion.slerp(rotationA, rotationB, t, rotation);
            result.setParameters(horizontalFocalLength, verticalFocalLength, horizontalPrincipalPoint,
                    verticalPrincipalPoint, skewness, rotation.getA(), rotation.getB(), rotation.getC(),
                    rotation.getD(), x, y, z);
        } catch (final NotAvailableException e) {
            // decomposition of a degenerate matrix (for instance one containing NaN) might not provide parameters
            throw new IllegalArgumentException(CAMERA_CANNOT_BE_DECOMPOSED, e);
        }
    }

    /**
     * Gets a rotation as a quaternion, creating a new one only if it is not already a quaternion.
     *
     * @param rotation rotation, which is not modified.
     * @return the rotation itself or an equivalent quaternion.
     */
    static Quaternion toQuaternion(final Rotation3D rotation) {
        return rotation instanceof Quaternion quaternion ? quaternion : rotation.toQuaternion();
    }

    /**
     * Gets a camera whose cached parameters are available and correspond to its matrix.
     *
     * @param camera camera, which is not modified.
     * @param result camera whose buffers are used.
     * @return the camera itself, or a decomposed copy of it.
     * @throws IllegalArgumentException if the camera cannot be decomposed.
     */
    static PinholeCamera toDecomposed(final PinholeCamera camera, final PinholeCamera result) {
        try {
            if (camera.areIntrinsicParametersAvailable() && camera.isCameraRotationAvailable()
                    && camera.isCameraCenterAvailable()
                    && result.matchesParameters(camera, toQuaternion(camera.getCameraRotation()))) {
                return camera;
            }

            final var copy = new PinholeCamera(camera.getInternalMatrix());
            copy.decompose();
            return copy;
        } catch (final CameraException | WrongSizeException | NotAvailableException e) {
            throw new IllegalArgumentException(CAMERA_CANNOT_BE_DECOMPOSED, e);
        }
    }

    /**
     * Checks that intrinsic parameters are finite.
     *
     * @param intrinsics intrinsic parameters to be checked.
     * @throws IllegalArgumentException if any parameter is not finite.
     */
    static void checkIntrinsicParameters(final PinholeCameraIntrinsicParameters intrinsics) {
        if (!Double.isFinite(intrinsics.getHorizontalFocalLength())
                || !Double.isFinite(intrinsics.getVerticalFocalLength())
                || !Double.isFinite(intrinsics.getHorizontalPrincipalPoint())
                || !Double.isFinite(intrinsics.getVerticalPrincipalPoint())
                || !Double.isFinite(intrinsics.getSkewness())) {
            throw new IllegalArgumentException("intrinsic parameters must be finite");
        }
    }

    /**
     * Checks that a 2D point has finite inhomogeneous coordinates.
     *
     * @param point point to be checked.
     * @throws IllegalArgumentException if the point is at infinity or its coordinates are not finite.
     */
    static void checkPoint(final Point2D point) {
        if (point.isAtInfinity() || !Double.isFinite(point.getInhomX()) || !Double.isFinite(point.getInhomY())) {
            throw new IllegalArgumentException(POINTS_MUST_BE_FINITE);
        }
    }

    /**
     * Checks that a 3D point has finite inhomogeneous coordinates.
     *
     * @param point point to be checked.
     * @throws IllegalArgumentException if the point is at infinity or its coordinates are not finite.
     */
    static void checkPoint(final Point3D point) {
        if (point.isAtInfinity() || !Double.isFinite(point.getInhomX()) || !Double.isFinite(point.getInhomY())
                || !Double.isFinite(point.getInhomZ())) {
            throw new IllegalArgumentException(POINTS_MUST_BE_FINITE);
        }
    }

    /**
     * Checks that a quaternion represents a rotation.
     *
     * @param q quaternion to be checked.
     * @throws IllegalArgumentException if the norm of the quaternion is zero or not finite.
     */
    static void checkQuaternion(final Quaternion q) {
        checkQuaternionNorm(q.getA(), q.getB(), q.getC(), q.getD());
    }

    /**
     * Checks that the components of a quaternion represent a rotation.
     *
     * @param a scalar part.
     * @param b first component of the vector part.
     * @param c second component of the vector part.
     * @param d third component of the vector part.
     * @throws IllegalArgumentException if the norm of the quaternion is zero or not finite.
     */
    static void checkQuaternionNorm(final double a, final double b, final double c, final double d) {
        final var norm = Math.sqrt(a * a + b * b + c * c + d * d);
        if (!(norm > 0.0 && norm < Double.POSITIVE_INFINITY)) {
            throw new IllegalArgumentException("quaternion norm must be finite and greater than zero");
        }
    }

    /**
     * Checks that the arguments of an interpolation are not null. It has a fixed number of parameters so that no
     * array is created.
     *
     * @param a      first value.
     * @param b      second value.
     * @param result instance receiving the result.
     * @throws IllegalArgumentException if any argument is null.
     */
    private static void checkNotNull(final Object a, final Object b, final Object result) {
        if (a == null || b == null || result == null) {
            throw new IllegalArgumentException("arguments must not be null");
        }
    }

    /**
     * Computes the linear interpolation of two values, which is exact at both ends.
     *
     * @param a first value.
     * @param b second value.
     * @param t interpolation factor.
     * @return the interpolated value.
     */
    private static double lerp(final double a, final double b, final double t) {
        return (1.0 - t) * a + t * b;
    }

    /**
     * Checks that an interpolation factor is valid.
     *
     * @param t interpolation factor.
     * @throws IllegalArgumentException if the factor is not between 0.0 and 1.0.
     */
    private static void checkFactor(final double t) {
        // the condition is negated so that NaN is rejected
        if (!(t >= 0.0 && t <= 1.0)) {
            throw new IllegalArgumentException("t must be between 0.0 and 1.0");
        }
    }

    /**
     * Checks that three arrays have the same length.
     *
     * @param first  length of the first array.
     * @param second length of the second array.
     * @param result length of the result array.
     * @throws IllegalArgumentException if lengths differ.
     */
    private static void checkSameLength(final int first, final int second, final int result) {
        if (first != result || second != result) {
            throw new IllegalArgumentException("arrays must have the same length");
        }
    }

    /**
     * Checks that a range is contained in an array.
     *
     * @param offset start of the range.
     * @param count  number of values of the range.
     * @param length length of the array.
     * @throws IllegalArgumentException if offset or count are negative, or the range exceeds the array.
     */
    private static void checkRange(final int offset, final int count, final int length) {
        // length - count cannot overflow, unlike offset + count
        if (count < 0 || offset < 0 || offset > length - count) {
            throw new IllegalArgumentException("range exceeds the array");
        }
    }

    /**
     * Checks that a result range does not partially overlap the range of an argument.
     *
     * @param sameArray    true if the argument and the result are the same array.
     * @param offset       start of the range of the argument.
     * @param resultOffset start of the result range.
     * @param count        number of values of the ranges.
     * @throws IllegalArgumentException if ranges partially overlap.
     */
    private static void checkOverlap(final boolean sameArray, final int offset, final int resultOffset,
                                     final int count) {
        if (sameArray && offset != resultOffset && Math.abs(offset - resultOffset) < count) {
            throw new IllegalArgumentException("result range partially overlaps an argument");
        }
    }
}
