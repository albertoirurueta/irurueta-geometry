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
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.InverseDistortion;
import com.irurueta.geometry.distortion.NormalizedDistortion;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;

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
 * temporary quaternions), cameras are already decomposed and distortions are {@link NormalizedDistortion} instances
 * (or {@link InverseDistortion} instances wrapping them), except for the exceptions thrown for invalid arguments,
 * and for the instances that are created once in a result that cannot receive values in place. Interpolating a
 * {@link RadialDistortion}, or a distortion not defined in this library, creates objects on every call.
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
     * Interpolates two euclidean transformations: translations are interpolated linearly and rotations spherically
     * through the shortest path.
     * <p>
     * Only rotations and translations are handled, hence {@link MetricTransformation3D} instances are not accepted,
     * so that a scale is never ignored silently. Use
     * {@link #interpolate(MetricTransformation3D, MetricTransformation3D, double, MetricTransformation3D)} for them.
     * <p>
     * The rotation of the result is a {@link Quaternion}. It is written in place when the result already has a
     * quaternion that is not used by any argument other than the result itself. Otherwise, a new quaternion is set
     * into the result, so that following calls create no objects.
     * <p>
     * The translation is written into the translation array of the result, unless that array is also the one of an
     * argument other than the result itself, in which case a new array is set into the result first. Hence arguments
     * are never modified. Other objects sharing the rotation or the translation array of the result are modified.
     *
     * @param a      first transformation.
     * @param b      second transformation.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated transformation is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null or is a metric transformation, if the factor is not
     *                                  between 0.0 and 1.0, if any translation is not finite, or if the norm of any
     *                                  quaternion is zero or not finite.
     */
    public static void interpolate(final EuclideanTransformation3D a, final EuclideanTransformation3D b,
                                   final double t, final EuclideanTransformation3D result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        if (a instanceof MetricTransformation3D || b instanceof MetricTransformation3D
                || result instanceof MetricTransformation3D) {
            throw new IllegalArgumentException(
                    "metric transformations must be interpolated with the metric transformation overload");
        }

        interpolatePose(a, b, t, result);
    }

    /**
     * Interpolates two metric transformations: translations and scales are interpolated linearly, and rotations
     * spherically through the shortest path.
     * <p>
     * The rotation and the translation of the result are written as described in
     * {@link #interpolate(EuclideanTransformation3D, EuclideanTransformation3D, double, EuclideanTransformation3D)}.
     *
     * @param a      first transformation.
     * @param b      second transformation.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated transformation is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, if any
     *                                  translation or scale is not finite, or if the norm of any quaternion is zero
     *                                  or not finite.
     */
    public static void interpolate(final MetricTransformation3D a, final MetricTransformation3D b, final double t,
                                   final MetricTransformation3D result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        final var scaleA = a.getScale();
        final var scaleB = b.getScale();
        if (!Double.isFinite(scaleA) || !Double.isFinite(scaleB)) {
            throw new IllegalArgumentException("scales must be finite");
        }

        // read before writing the result, which can be one of the arguments
        final var scale = lerp(scaleA, scaleB, t);
        interpolatePose(a, b, t, result);
        result.setScale(scale);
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
        interpolateCameras(a, b, t, result, null, null, null);
    }

    /**
     * Interpolates two distortions of the same model: each parameter is interpolated linearly, as
     * {@code (1 - t) * a + t * b}.
     * <p>
     * The three distortions must have the same concrete class, the same kind and the same number of parameters.
     * {@link InverseDistortion} instances are interpolated through the distortions that they wrap, to which the same
     * rules apply, and cannot be mixed with other distortions. For a {@link RadialDistortion}, the center (a null one
     * being the origin, as in that class), the horizontal and vertical focal lengths and the skew are also
     * interpolated linearly. The result of a radial distortion keeps a null center only if it was null and the
     * interpolated center is the origin; otherwise a new point is set as its center.
     * <p>
     * Arguments are not modified. If an inverse result is not a (resp. b) but wraps the same instance as it does, the
     * result first receives its own copy of the wrapped distortion.
     * <p>
     * No objects are created after the first call with a result for {@link NormalizedDistortion} instances, except
     * for what a subclass needs to refresh its own cached values. Every call creates objects for a
     * {@link RadialDistortion} and for distortions not defined in this library.
     *
     * @param a      first distortion.
     * @param b      second distortion.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated distortion is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, if the
     *                                  distortions do not have the same class, kind and number of parameters, if any
     *                                  value is not finite, or if the interpolated values are not valid for the
     *                                  result (for instance a radial distortion whose interpolated focal length is
     *                                  zero). The parameters of the result are not modified.
     */
    // instances are compared by identity to know whether they are shared
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    public static void interpolate(final Distortion a, final Distortion b, final double t, final Distortion result) {
        checkNotNull(a, b, result);
        checkFactor(t);

        var first = a;
        var second = b;
        var target = result;
        checkCompatible(first, second, target);
        while (target instanceof InverseDistortion inverse) {
            first = ((InverseDistortion) first).getDistortion();
            second = ((InverseDistortion) second).getDistortion();
            target = inverse.getDistortion();
            checkCompatible(first, second, target);
        }

        // only inverse distortions can share a wrapped instance while being different instances
        if (result != a && target == first || result != b && target == second) {
            result.copyFrom(result);
            target = result;
            while (target instanceof InverseDistortion inverse) {
                target = inverse.getDistortion();
            }
        }

        if (target instanceof NormalizedDistortion normalized) {
            normalized.setInterpolatedParameters((NormalizedDistortion) first, (NormalizedDistortion) second, t);
        } else if (target instanceof RadialDistortion radial) {
            interpolateRadial((RadialDistortion) first, (RadialDistortion) second, t, radial);
        } else {
            target.setParameters(interpolateParameters(first, second, t));
        }
    }

    /**
     * Interpolates two distorted pinhole cameras: their cameras are interpolated as described in
     * {@link #interpolate(PinholeCamera, PinholeCamera, double, PinholeCamera)} into the camera of the result, and
     * their distortions as described in {@link #interpolate(Distortion, Distortion, double, Distortion)} into the
     * distortion of the result. Both are validated before anything is written.
     * <p>
     * Arguments are not modified. If the result is not a (resp. b) but shares its camera or its distortion instance
     * with it, the result first receives its own instance. Other objects sharing the camera or the distortion of the
     * result are modified.
     * <p>
     * No objects are created after the first call with a result when the cameras and the distortions meet the
     * conditions of those methods.
     *
     * @param a      first distorted camera.
     * @param b      second distorted camera.
     * @param t      interpolation factor, between 0.0 and 1.0.
     * @param result instance where the interpolated distorted camera is stored. It can be a or b.
     * @throws IllegalArgumentException if any argument is null, if the factor is not between 0.0 and 1.0, or if the
     *                                  cameras or the distortions cannot be interpolated. The values of the result
     *                                  are not modified.
     */
    // instances are compared by identity to know whether they are shared
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    public static void interpolate(final DistortedPinholeCamera a, final DistortedPinholeCamera b, final double t,
                                   final DistortedPinholeCamera result) {
        checkNotNull(a, b, result);
        checkFactor(t);
        // get the arguments before the instances of the result, which can be one of them, are replaced
        final var cameraA = a.getCamera();
        final var cameraB = b.getCamera();
        final var distortionA = a.getDistortion();
        final var distortionB = b.getDistortion();

        var camera = result.getCamera();
        if (result != a && camera == cameraA || result != b && camera == cameraB) {
            // all its values are going to be set
            camera = new PinholeCamera();
        }
        var distortion = result.getDistortion();
        if (result != a && distortion == distortionA || result != b && distortion == distortionB) {
            distortion = distortion.copy();
        }

        interpolateCameras(cameraA, cameraB, t, camera, distortionA, distortionB, distortion);

        result.setCamera(camera);
        result.setDistortion(distortion);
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
     * Sets the center, focal lengths and skew of a radial distortion. A null center is kept if the new one is the
     * origin, which is what a null center means; otherwise a new point is set, so that a point shared with other
     * objects is never modified.
     *
     * @param result                distortion to be set.
     * @param centerX               x coordinate of the center.
     * @param centerY               y coordinate of the center.
     * @param horizontalFocalLength horizontal focal length.
     * @param verticalFocalLength   vertical focal length.
     * @param skew                  skew.
     * @throws IllegalArgumentException if the intrinsic parameters are not valid (the distortion is not modified).
     */
    static void setRadialIntrinsics(
            final RadialDistortion result, final double centerX, final double centerY,
            final double horizontalFocalLength, final double verticalFocalLength, final double skew) {
        final var center = centerX == 0.0 && centerY == 0.0 && result.getCenter() == null
                ? null : new InhomogeneousPoint2D(centerX, centerY);
        try {
            result.setIntrinsic(center, horizontalFocalLength, verticalFocalLength, skew);
        } catch (final RadialDistortionException e) {
            throw new IllegalArgumentException("invalid intrinsic parameters of radial distortion", e);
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
     * Interpolates the rotations and translations of two transformations, whose scales are ignored.
     *
     * @param a      first transformation.
     * @param b      second transformation.
     * @param t      interpolation factor, already checked.
     * @param result instance receiving rotation and translation.
     * @throws IllegalArgumentException if any translation is not finite, or if the norm of any quaternion is zero or
     *                                  not finite.
     */
    // instances are compared by identity to know whether they are shared
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    private static void interpolatePose(final EuclideanTransformation3D a, final EuclideanTransformation3D b,
                                        final double t, final EuclideanTransformation3D result) {
        final var rotationA = toQuaternion(a.getRotation());
        final var rotationB = toQuaternion(b.getRotation());
        checkQuaternion(rotationA);
        checkQuaternion(rotationB);

        final var translationA = a.getTranslation();
        final var translationB = b.getTranslation();
        checkTranslation(translationA);
        checkTranslation(translationB);
        // read all values before writing the result, which can be one of the arguments
        final var x = lerp(translationA[0], translationB[0], t);
        final var y = lerp(translationA[1], translationB[1], t);
        final var z = lerp(translationA[2], translationB[2], t);

        final var rotation = result.getRotation();
        if (rotation instanceof Quaternion target && (result == a || rotation != a.getRotation())
                && (result == b || rotation != b.getRotation())) {
            Quaternion.slerp(rotationA, rotationB, t, target);
        } else {
            final var target = new Quaternion();
            Quaternion.slerp(rotationA, rotationB, t, target);
            result.setRotation(target);
        }

        final var translation = result.getTranslation();
        if (result != a && translation == translationA || result != b && translation == translationB) {
            result.setTranslation(new double[translation.length]);
        }
        result.setTranslation(x, y, z);
    }

    /**
     * Interpolates two pinhole cameras and, if a result distortion is given, two distortions. Everything is validated
     * before anything is written, and the distortion is written first since it is the only part that can fail once
     * the cameras have been validated.
     *
     * @param a                first camera.
     * @param b                second camera.
     * @param t                interpolation factor, already checked.
     * @param result           camera receiving the result.
     * @param distortionA      first distortion, or null if there are no distortions.
     * @param distortionB      second distortion, or null if there are no distortions.
     * @param distortionResult distortion receiving the result, or null if there are no distortions.
     * @throws IllegalArgumentException if the cameras or the distortions cannot be interpolated.
     */
    private static void interpolateCameras(
            final PinholeCamera a, final PinholeCamera b, final double t, final PinholeCamera result,
            final Distortion distortionA, final Distortion distortionB, final Distortion distortionResult) {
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

            if (distortionResult != null) {
                interpolate(distortionA, distortionB, t, distortionResult);
            }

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
     * Interpolates two radial distortions of the same number of parameters.
     *
     * @param a      first distortion.
     * @param b      second distortion.
     * @param t      interpolation factor, already checked.
     * @param result distortion receiving the result.
     * @throws IllegalArgumentException if any value is not finite or the interpolated intrinsic parameters are not
     *                                  valid.
     */
    private static void interpolateRadial(final RadialDistortion a, final RadialDistortion b, final double t,
                                          final RadialDistortion result) {
        final var parameters = interpolateParameters(a, b, t);
        final var centerA = a.getCenter();
        final var centerB = b.getCenter();
        final var centerX = interpolateFinite(centerA != null ? centerA.getInhomX() : 0.0,
                centerB != null ? centerB.getInhomX() : 0.0, t);
        final var centerY = interpolateFinite(centerA != null ? centerA.getInhomY() : 0.0,
                centerB != null ? centerB.getInhomY() : 0.0, t);
        final var horizontalFocalLength = interpolateFinite(a.getHorizontalFocalLength(),
                b.getHorizontalFocalLength(), t);
        final var verticalFocalLength = interpolateFinite(a.getVerticalFocalLength(),
                b.getVerticalFocalLength(), t);
        final var skew = interpolateFinite(a.getSkew(), b.getSkew(), t);

        // intrinsic parameters are set first, since they are the ones that can be rejected
        setRadialIntrinsics(result, centerX, centerY, horizontalFocalLength, verticalFocalLength, skew);
        result.setParameters(parameters);
    }

    /**
     * Interpolates the parameters of two distortions having the same number of them.
     *
     * @param a first distortion.
     * @param b second distortion.
     * @param t interpolation factor.
     * @return a new array containing the interpolated parameters.
     * @throws IllegalArgumentException if any parameter is not finite.
     */
    private static double[] interpolateParameters(final Distortion a, final Distortion b, final double t) {
        final var first = a.getParameters();
        final var second = b.getParameters();
        final var result = new double[first.length];
        for (var i = 0; i < result.length; i++) {
            result[i] = interpolateFinite(first[i], second[i], t);
        }
        return result;
    }

    /**
     * Interpolates two values that must be finite.
     *
     * @param a first value.
     * @param b second value.
     * @param t interpolation factor.
     * @return the interpolated value.
     * @throws IllegalArgumentException if any value is not finite.
     */
    private static double interpolateFinite(final double a, final double b, final double t) {
        if (!Double.isFinite(a) || !Double.isFinite(b)) {
            throw new IllegalArgumentException("distortion values must be finite");
        }
        return lerp(a, b, t);
    }

    /**
     * Checks that three distortions can be interpolated.
     *
     * @param a      first distortion.
     * @param b      second distortion.
     * @param result distortion receiving the result.
     * @throws IllegalArgumentException if their classes, kinds or numbers of parameters differ.
     */
    private static void checkCompatible(final Distortion a, final Distortion b, final Distortion result) {
        if (a.getClass() != result.getClass() || b.getClass() != result.getClass()
                || a.getKind() != result.getKind() || b.getKind() != result.getKind()
                || a.getNumberOfParameters() != result.getNumberOfParameters()
                || b.getNumberOfParameters() != result.getNumberOfParameters()) {
            throw new IllegalArgumentException("distortions must have the same class, kind and number of parameters");
        }
    }

    /**
     * Checks that a translation is finite.
     *
     * @param translation translation.
     * @throws IllegalArgumentException if any component is not finite.
     */
    private static void checkTranslation(final double[] translation) {
        if (!Double.isFinite(translation[0]) || !Double.isFinite(translation[1])
                || !Double.isFinite(translation[2])) {
            throw new IllegalArgumentException("translations must be finite");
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
