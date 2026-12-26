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
package com.irurueta.geometry.distortion;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.estimators.LMSERadialDistortionEstimator;

import java.io.Serializable;
import java.util.ArrayList;

/**
 * Class implementing Brown's radial distortion.
 * This kind of distortion is usually modelled after the distortion introduced
 * by lenses on cameras when taking short range pictures using wide angle
 * lenses.
 * Brown's radial distortion typically follow an expression such as:
 * xd = xu + (xu - xc)*(K1*r^2 + K2*r^4 + ...)
 * yd = yu + (yu - yc)*(K1*r^2 + K2*r^4 + ...),
 * where (xu, yu) stands for the undistorted point coordinates,
 * (xd, yd) stands for the distorted point coordinates,
 * (xc, yc) stands for the distortion center,
 * r^2 is typically (xu - xc)^2 + (yu - yc)^2 stands for the squared distance
 * of the distorted point respect to the distortion center. r^2 is computed
 * taking into account provided intrinsic parameters
 * And K1, K2 are the distortion parameters. Usually K1 dominates and K2 is
 * much smaller. Further terms are usually neglected as they are not meaningful
 * and typically produce numerical instabilities, but can also be provided in
 * array form.
 * <p>
 * NOTE: in order to be able to converge to correct values when computing
 * distortions, RadialDistortion should work with normalized point coordinates
 * between -1.0 and 1.0.
 * <p>
 * Formula (with the default intrinsics, focal lengths equal to one, no skew, c = center):
 * {@code x_d = x_u + (x_u - c) * (k1 r^2 + k2 r^4 + ...)}, where r is the distance of the undistorted point to
 * the center once normalised with the intrinsic parameters.
 * <p>
 * Parameter order (see {@link DistortionKind#BROWN_RADIAL_DISTORTION}): {@code k1, k2, ...}, any number of them.
 * <p>
 * Validity: the model is only meaningful while the distorted radius grows monotonically with the undistorted
 * one, otherwise several undistorted points map to the same distorted one. This usually holds for the small
 * coefficients typical of lenses and for normalised points within the usual field of view.
 * <p>
 * Accuracy of un-distortion: {@link #undistort(Point2D, Point2D)} is iterative and uses
 * {@link #DEFAULT_MAX_ITERS} iterations and a tolerance of {@link #DEFAULT_TOLERANCE}. Those defaults are kept
 * for compatibility with irurueta-ar and do not reach an accuracy of 1e-9. For more accuracy use
 * {@link #undistort(Point2D, Point2D, int, double)} with more iterations and a smaller tolerance (e.g. 200
 * iterations and 1e-14).
 * <p>
 * Non finite points: {@code distort} and both {@code undistort} throw a {@link DistortionException} if a
 * coordinate of the point is not finite (including a point at infinity) or the result is not finite (e.g. because of
 * an overflow, or {@code 1 + s = 0} in {@code undistort}), as the other distortion models do, and then the output
 * point is not modified.
 * <p>
 * Wrong points: no exception is raised because of the model itself, so {@code undistort} may silently return a wrong
 * but finite point when the distorted point is beyond the fold of the model (where the distorted radius stops
 * growing, e.g. {@code k1 = -0.3} at a radius of 0.8, which returns -0.194), or when the fixed point iteration
 * diverges (strong pincushion, e.g. {@code k1 = 0.5} and the image of 1.5, which returns 2.36). Use
 * {@link #isUndistortedPointValid(Point2D, Point2D, double)} to detect it, or use
 * {@link BrownConradyDistortion} with {@code p1 = p2 = 0}, which is the same radial model and throws a
 * {@link DistortionException} instead.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-radial.html">Lens distortion: Brown radial model</a>.
 */
@SuppressWarnings("DuplicatedCode")
public class RadialDistortion extends Distortion implements Serializable {


    /**
     * Defines default focal length if none is defined.
     */
    public static final double DEFAULT_FOCAL_LENGTH = 1.0;

    /**
     * Defines default skewness if none is defined.
     */
    public static final double DEFAULT_SKEW = 0.0;

    /**
     * Default maximum number of iterations to do when attempting to un-distort
     * a point if convergence is not reached.
     */
    public static final int DEFAULT_MAX_ITERS = 20;

    /**
     * Default tolerance to consider point convergence when un-distorting a point.
     */
    public static final double DEFAULT_TOLERANCE = 1e-5;

    /**
     * Serialization version. It is the value that was computed for the class before it declared one, so that
     * previously serialized instances can still be read.
     */
    private static final long serialVersionUID = 3906481192689087797L;

    /**
     * Message of the exception raised when a coordinate of the input point is not finite.
     */
    private static final String NON_FINITE_INPUT = "Non finite input";

    /**
     * Message of the exception raised when a coordinate of the result is not finite.
     */
    private static final String NON_FINITE_RESULT = "Non finite result";

    /**
     * Radial distortion center.
     */
    private Point2D center;

    /**
     * Radial distortion parameters.
     */
    private double[] kParams;

    /**
     * Horizontal focal length expressed in pixels.
     */
    private double horizontalFocalLength;

    /**
     * Vertical focal length expressed in pixels.
     */
    private double verticalFocalLength;

    /**
     * Skew in pixels.
     */
    private double skew;

    /**
     * Inverse of intrinsic parameters' matrix.
     */
    private Matrix kInv;

    /**
     * Constructor.
     */
    public RadialDistortion() {
        try {
            setIntrinsic(null, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Constructor with radial distortion parameters and center assumed to be
     * at the origin of coordinates (0, 0).
     *
     * @param k1 first degree distortion parameter.
     * @param k2 second degree distortion parameter.
     */
    public RadialDistortion(final double k1, final double k2) {
        kParams = new double[]{k1, k2};
        try {
            setIntrinsic(null, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Constructor with radial distortion parameters and center assumed to be
     * at the origin of coordinates (0, 0).
     *
     * @param kParams radial distortion parameters of any length.
     * @throws IllegalArgumentException if radial distortion parameters is null.
     */
    public RadialDistortion(final double[] kParams) {
        if (kParams == null) {
            throw new IllegalArgumentException();
        }
        this.kParams = kParams;
        try {
            setIntrinsic(null, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
        } catch (final RadialDistortionException ignore) {
            // never happens
        }
    }

    /**
     * Constructor with radial distortion parameters and center.
     *
     * @param k1     first degree distortion parameter.
     * @param k2     second degree distortion parameter.
     * @param center center of radial distortion. If null it is assumed to be
     *               at the origin of coordinates (0, 0), which is the typical value.
     * @throws IllegalArgumentException if the center is not finite.
     */
    public RadialDistortion(final double k1, final double k2, final Point2D center) {
        this(k1, k2);
        setIntrinsicUnchecked(center, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
    }

    /**
     * Constructor with radial distortion parameters and center.
     *
     * @param kParams radial distortion parameters of any length.
     * @param center  center of radial distortion. If null it is assumed to be
     *                at the origin of coordinates (0, 0), which is the typical value.
     * @throws IllegalArgumentException if radial distortion parameters is null or the center is not finite.
     */
    public RadialDistortion(final double[] kParams, final Point2D center) {
        this(kParams);
        setIntrinsicUnchecked(center, DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, DEFAULT_SKEW);
    }

    /**
     * Constructor with radial distortion parameters, center and other
     * camera intrinsic parameters.
     *
     * @param k1                    first degree distortion parameter.
     * @param k2                    second degree distortion parameter.
     * @param center                center of radial distortion. If null it is assumed to be at
     *                              the origin of coordinates (0, 0), which is the typical value.
     * @param horizontalFocalLength horizontal focal length expressed in pixels.
     * @param verticalFocalLength   vertical focal length expressed in pixels.
     * @param skew                  skew expressed in pixels.
     * @throws RadialDistortionException if provided focal lengths are
     *                                   degenerate (i.e. zero).
     */
    public RadialDistortion(
            final double k1, final double k2, final Point2D center, final double horizontalFocalLength,
            final double verticalFocalLength, final double skew) throws RadialDistortionException {
        this(k1, k2);
        setIntrinsic(center, horizontalFocalLength, verticalFocalLength, skew);
    }

    /**
     * Constructor with radial distortion parameters, center and other camera
     * intrinsic parameters.
     *
     * @param kParams               radial distortion parameters of any length.
     * @param center                center of radial distortion. If null it is assumed to be at
     *                              the origin of coordinates (0, 0), which is the typical value.
     * @param horizontalFocalLength horizontal focal length expressed in pixels.
     * @param verticalFocalLength   vertical focal length expressed in pixels.
     * @param skew                  skew expressed in pixels.
     * @throws RadialDistortionException if provided focal lengths are
     *                                   degenerate (i.e. zero).
     * @throws IllegalArgumentException  if radial distortion parameters is null.
     */
    public RadialDistortion(final double[] kParams, final Point2D center, final double horizontalFocalLength,
                            final double verticalFocalLength, final double skew) throws RadialDistortionException {
        this(kParams);
        setIntrinsic(center, horizontalFocalLength, verticalFocalLength, skew);
    }

    /**
     * Constructor with points and distortion center.
     *
     * @param distortedPoint1   1st distorted point (i.e. measured).
     * @param distortedPoint2   2nd distorted point (i.e. measured).
     * @param undistortedPoint1 1st undistorted point (i.e. ideal).
     * @param undistortedPoint2 2nd undistorted point (i.e. undistorted).
     * @param distortionCenter  distortion center or null if center is at origin
     *                          of coordinates (which is the typical value).
     * @throws RadialDistortionException if distortion could not be estimated.
     */
    public RadialDistortion(final Point2D distortedPoint1, final Point2D distortedPoint2,
                            final Point2D undistortedPoint1, final Point2D undistortedPoint2,
                            final Point2D distortionCenter) throws RadialDistortionException {
        this();

        setFromPointsAndCenter(distortedPoint1, distortedPoint2, undistortedPoint1, undistortedPoint2,
                distortionCenter);
    }

    /**
     * Copy constructor.
     *
     * @param other instance to copy from.
     * @throws NullPointerException if provided instance is {@code null}.
     */
    public RadialDistortion(final RadialDistortion other) {
        this();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public RadialDistortion copy() {
        return new RadialDistortion(this);
    }

    /**
     * Replaces the whole state of this instance with the state of provided instance: center, distortion
     * parameters (which might be null), focal lengths, skew and inverse of the intrinsic matrix.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if provided instance is {@code null}.
     * @throws IllegalArgumentException if provided instance is not of the same concrete class as this instance
     *                                  (this instance is left unmodified).
     */
    @Override
    public void copyFrom(final Distortion other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        final var source = (RadialDistortion) other;
        center = source.center != null ? source.center.copy() : null;
        kParams = source.kParams != null ? source.kParams.clone() : null;
        horizontalFocalLength = source.horizontalFocalLength;
        verticalFocalLength = source.verticalFocalLength;
        skew = source.skew;
        kInv = source.kInv != null ? new Matrix(source.kInv) : null;
    }

    /**
     * Estimates this radial distortion from points and distortion center.
     * The current focal lengths and skew of this instance are used, together with the provided center.
     *
     * @param distortedPoint1   1st distorted point (i.e. measured).
     * @param distortedPoint2   2nd distorted point (i.e. measured).
     * @param undistortedPoint1 1st undistorted point (i.e. ideal).
     * @param undistortedPoint2 2nd undistorted point (i.e. undistorted).
     * @param distortionCenter  distortion center or null if center is at origin
     *                          of coordinates (which is the typical value).
     * @throws RadialDistortionException if distortion could not be estimated. In this case this instance is not
     *                                   modified.
     */
    public final void setFromPointsAndCenter(
            final Point2D distortedPoint1, final Point2D distortedPoint2,
            final Point2D undistortedPoint1, final Point2D undistortedPoint2, final Point2D distortionCenter)
            throws RadialDistortionException {

        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();

        distortedPoints.add(distortedPoint1);
        distortedPoints.add(distortedPoint2);

        undistortedPoints.add(undistortedPoint1);
        undistortedPoints.add(undistortedPoint2);

        try {
            final var estimator = new LMSERadialDistortionEstimator(distortedPoints, undistortedPoints,
                    distortionCenter);
            estimator.setIntrinsic(distortionCenter, horizontalFocalLength, verticalFocalLength, skew);
            estimator.setLMSESolutionAllowed(false);
            final var distortion = estimator.estimate();

            setIntrinsic(distortionCenter, horizontalFocalLength, verticalFocalLength, skew);
            kParams = distortion.kParams;
        } catch (final GeometryException e) {
            throw new RadialDistortionException(e);
        }
    }

    /**
     * Returns radial distortion center.
     *
     * @return radial distortion center.
     */
    public Point2D getCenter() {
        return center;
    }

    /**
     * Sets radial distortion center.
     *
     * @param center radial distortion center to be set.
     * @throws IllegalArgumentException if the center is not finite (the previous values are kept).
     */
    public void setCenter(final Point2D center) {
        setIntrinsicUnchecked(center, horizontalFocalLength, verticalFocalLength, skew);
    }

    /**
     * Returns horizontal focal length expressed in pixels.
     *
     * @return horizontal focal length expressed in pixels.
     */
    public double getHorizontalFocalLength() {
        return horizontalFocalLength;
    }

    /**
     * Sets horizontal focal length expressed in pixels.
     *
     * @param horizontalFocalLength horizontal focal length expressed in pixels.
     * @throws RadialDistortionException if provided value is degenerate (i.e.
     *                                   zero) or not finite. In this case the previous values are kept.
     */
    public void setHorizontalFocalLength(final double horizontalFocalLength) throws RadialDistortionException {
        setIntrinsic(center, horizontalFocalLength, verticalFocalLength, skew);
    }

    /**
     * Returns vertical focal length expressed in pixels.
     *
     * @return vertical focal length expressed in pixels.
     */
    public double getVerticalFocalLength() {
        return verticalFocalLength;
    }

    /**
     * Sets vertical focal length expressed in pixels.
     *
     * @param verticalFocalLength vertical focal length expressed in pixels.
     * @throws RadialDistortionException if provided value is degenerate (i.e.
     *                                   zero) or not finite. In this case the previous values are kept.
     */
    public void setVerticalFocalLength(final double verticalFocalLength) throws RadialDistortionException {
        setIntrinsic(center, horizontalFocalLength, verticalFocalLength, skew);
    }

    /**
     * Returns skew expressed in pixels.
     *
     * @return skew expressed in pixels.
     */
    public double getSkew() {
        return skew;
    }

    /**
     * Sets skew expressed in pixels.
     *
     * @param skew skew expressed in pixels.
     * @throws IllegalArgumentException if the skew is not finite (the previous values are kept).
     */
    public void setSkew(final double skew) {
        setIntrinsicUnchecked(center, horizontalFocalLength, verticalFocalLength, skew);
    }

    /**
     * Returns pinhole camera intrinsic parameters associated to this distortion.
     *
     * @return pinhole camera intrinsic parameters associated to this distortion.
     */
    public PinholeCameraIntrinsicParameters getIntrinsic() {
        return new PinholeCameraIntrinsicParameters(horizontalFocalLength,
                verticalFocalLength,
                center != null ? center.getInhomX() : 0.0,
                center != null ? center.getInhomY() : 0.0,
                skew);
    }

    /**
     * Sets intrinsic parameters from pinhole camera.
     *
     * @param intrinsic intrinsic parameters to be set.
     * @throws RadialDistortionException if focal length is degenerate (i.e.
     *                                   zero) or any value is not finite. In this case the previous values are
     *                                   kept.
     */
    public void setIntrinsic(final PinholeCameraIntrinsicParameters intrinsic) throws RadialDistortionException {
        setIntrinsic(new InhomogeneousPoint2D(
                intrinsic.getHorizontalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint()),
                intrinsic.getHorizontalFocalLength(),
                intrinsic.getVerticalFocalLength(),
                intrinsic.getSkewness());
    }

    /**
     * Sets intrinsic parameters.
     *
     * @param center                radial distortion center.
     * @param horizontalFocalLength horizontal focal length expressed in pixels.
     * @param verticalFocalLength   vertical focal length expressed in pixels.
     * @param skew                  skew expressed in pixels.
     * @throws RadialDistortionException if focal length is degenerate (i.e.
     *                                   zero), any value is not finite or the intrinsic matrix cannot be
     *                                   inverted. In this case the previous values are kept.
     */
    public final void setIntrinsic(
            final Point2D center, final double horizontalFocalLength, final double verticalFocalLength,
            final double skew) throws RadialDistortionException {
        if (!Double.isFinite(horizontalFocalLength) || !Double.isFinite(verticalFocalLength)
                || !Double.isFinite(skew)
                || center != null && (!Double.isFinite(center.getInhomX()) || !Double.isFinite(center.getInhomY()))) {
            throw new RadialDistortionException("Non finite intrinsic parameters");
        }

        try {
            // initially matrix is zero
            final var k = new Matrix(3, 3);

            k.setElementAt(0, 0, horizontalFocalLength);
            k.setElementAt(1, 1, verticalFocalLength);
            k.setElementAt(0, 1, skew);
            if (center != null) {
                // if center is not provided, values are zero
                k.setElementAt(0, 2, center.getInhomX());
                k.setElementAt(1, 2, center.getInhomY());
            }
            k.setElementAt(2, 2, 1.0);

            // the inverse is computed into a new matrix so that nothing changes if it fails
            final var inverse = Utils.inverse(k);
            if (!isFinite(inverse)) {
                throw new RadialDistortionException("Non finite inverse of intrinsic parameters");
            }

            this.center = center;
            this.horizontalFocalLength = horizontalFocalLength;
            this.verticalFocalLength = verticalFocalLength;
            this.skew = skew;
            this.kInv = inverse;
        } catch (final AlgebraException e) {
            throw new RadialDistortionException(e);
        }
    }

    /**
     * Returns first degree distortion parameter or zero if not available.
     *
     * @return first degree distortion parameter or zero if not available.
     */
    public double getK1() {
        return kParams != null && kParams.length > 0 ? kParams[0] : 0.0;
    }

    /**
     * Sets first degree distortion parameter.
     *
     * @param k1 first degree distortion parameter.
     */
    public void setK1(final double k1) {
        if (kParams == null || kParams.length < 1) {
            kParams = new double[1];
        }
        kParams[0] = k1;
    }

    /**
     * Returns second degree distortion parameter or zero if not available.
     *
     * @return second degree distortion parameter or zero if not available.
     */
    public double getK2() {
        return kParams != null && kParams.length > 1 ? kParams[1] : 0.0;
    }

    /**
     * Sets second degree distortion parameter.
     *
     * @param k2 second degree distortion parameter to be set.
     */
    public void setK2(final double k2) {
        if (kParams == null || kParams.length < 2) {
            final var kp = new double[2];
            kp[0] = getK1();
            this.kParams = kp;
        }
        kParams[1] = k2;
    }

    /**
     * Returns all radial distortion parameters. Typically only first and second
     * degree radial distortion parameters are used.
     *
     * @return all radial distortion parameters.
     */
    public double[] getKParams() {
        return kParams;
    }

    /**
     * Sets all radial distortion parameters. With this method more than 2
     * radial distortion parameters can be set if needed.
     *
     * @param kParams radial distortion parameters to be set.
     */
    public void setKParams(final double[] kParams) {
        this.kParams = kParams;
    }

    /**
     * Distorts provided 2D point and stores result into provided distorted
     * point.
     *
     * @param undistortedPoint undistorted point to be undistorted.
     * @param distortedPoint   distorted point where result is stored.
     * @throws DistortionException raised if a coordinate of the undistorted point is not finite (e.g. a point at
     *                             infinity), or the result is not finite (e.g. because of an overflow). In this
     *                             case the distorted point is not modified.
     */
    @Override
    public void distort(final Point2D undistortedPoint, final Point2D distortedPoint) throws DistortionException {

        if (!Double.isFinite(undistortedPoint.getInhomX()) || !Double.isFinite(undistortedPoint.getInhomY())) {
            throw new DistortionException(NON_FINITE_INPUT);
        }

        undistortedPoint.normalize();

        final var uHomX = undistortedPoint.getHomX();
        final var uHomY = undistortedPoint.getHomY();
        final var uHomW = undistortedPoint.getHomW();

        // multiply mKinv with homogeneous undistorted point coordinates
        // to normalize them respect to principal point and image size
        final var uNormHomX = kInv.getElementAt(0, 0) * uHomX
                + kInv.getElementAt(0, 1) * uHomY
                + kInv.getElementAt(0, 2) * uHomW;
        final double uNormHomY = kInv.getElementAt(1, 0) * uHomX
                + kInv.getElementAt(1, 1) * uHomY
                + kInv.getElementAt(1, 2) * uHomW;
        final double uNormHomW = kInv.getElementAt(2, 0) * uHomX
                + kInv.getElementAt(2, 1) * uHomY
                + kInv.getElementAt(2, 2) * uHomW;

        final var uNormInhomX = uNormHomX / uNormHomW;
        final var uNormInhomY = uNormHomY / uNormHomW;

        final var r2 = uNormInhomX * uNormInhomX + uNormInhomY * uNormInhomY;
        var r = r2;

        var sum = 0.0;
        if (kParams != null) {
            for (final var kParam : kParams) {
                sum += kParam * r;
                r *= r2;
            }
        }

        final var uInhomX = uHomX / uHomW;
        final var uInhomY = uHomY / uHomW;

        var centerX = 0.0;
        var centerY = 0.0;
        if (center != null) {
            centerX = center.getInhomX();
            centerY = center.getInhomY();
        }

        final var dInhomX = uInhomX + (uInhomX - centerX) * sum;
        final var dInhomY = uInhomY + (uInhomY - centerY) * sum;

        if (!Double.isFinite(dInhomX) || !Double.isFinite(dInhomY)) {
            throw new DistortionException(NON_FINITE_RESULT);
        }

        distortedPoint.setInhomogeneousCoordinates(dInhomX, dInhomY);
    }

    /**
     * Un-distorts provided 2D point and stores result into provided undistorted
     * point.
     * <p>
     * A {@link DistortionException} is raised if a coordinate of the distorted point is not finite, or the result
     * is not finite, and then the undistorted point is not modified. No other exception is raised because of the
     * model, so a wrong but finite point may be returned when the distorted point is beyond the fold of the model
     * or when the fixed point iteration diverges (strong pincushion). Check the result with {@link #isUndistortedPointValid(Point2D, Point2D, double)}:
     * <pre>{@code
     * distortion.undistort(distorted, undistorted);
     * if (!distortion.isUndistortedPointValid(distorted, undistorted, 1e-3)) {
     *     // the point is beyond the fold or the iteration diverged
     * }
     * }</pre>
     * {@link BrownConradyDistortion} with {@code p1 = p2 = 0} throws a {@link DistortionException} instead.
     *
     * @param distortedPoint   distorted point to be undistorted
     * @param undistortedPoint undistorted point where result is stored
     * @throws DistortionException raised if a coordinate of the distorted point or of the result is not finite.
     */
    @Override
    public void undistort(final Point2D distortedPoint, final Point2D undistortedPoint)
            throws DistortionException {
        undistort(distortedPoint, undistortedPoint, DEFAULT_MAX_ITERS, DEFAULT_TOLERANCE);
    }

    /**
     * Un-distorts provided 2D point and stores result into provided undistorted
     * point.
     * <p>
     * A {@link DistortionException} is raised if a coordinate of the distorted point is not finite, or the result
     * is not finite, and then the undistorted point is not modified. No other exception is raised because of the
     * model, so a wrong but finite point may be returned when the distorted point is beyond the fold of the model
     * or when the fixed point iteration diverges (strong pincushion). Check the result with {@link #isUndistortedPointValid(Point2D, Point2D, double)}:
     * <pre>{@code
     * distortion.undistort(distorted, undistorted);
     * if (!distortion.isUndistortedPointValid(distorted, undistorted, 1e-3)) {
     *     // the point is beyond the fold or the iteration diverged
     * }
     * }</pre>
     * {@link BrownConradyDistortion} with {@code p1 = p2 = 0} throws a {@link DistortionException} instead.
     *
     * @param distortedPoint   distorted point to be undistorted.
     * @param undistortedPoint undistorted point where result is stored.
     * @param maxIters         maximum number of iterations to un-distort a point in case
     *                         that convergence is not reached.
     * @param tolerance        tolerance to indicate that convergence has been reached.
     * @throws IllegalArgumentException if maxIters is not positive or tolerance is not positive (or is NaN).
     * @throws DistortionException      raised if a coordinate of the distorted point or of the result is not
     *                                  finite. In this case the undistorted point is not modified.
     */
    public void undistort(final Point2D distortedPoint, final Point2D undistortedPoint, final int maxIters,
                          final double tolerance) throws DistortionException {
        if (maxIters <= 0) {
            throw new IllegalArgumentException();
        }
        if (Double.isNaN(tolerance) || tolerance <= 0.0) {
            throw new IllegalArgumentException();
        }

        if (!Double.isFinite(distortedPoint.getInhomX()) || !Double.isFinite(distortedPoint.getInhomY())) {
            throw new DistortionException(NON_FINITE_INPUT);
        }

        distortedPoint.normalize();

        final var dHomX = distortedPoint.getHomX();
        final var dHomY = distortedPoint.getHomY();
        final var dHomW = distortedPoint.getHomW();

        // the initial estimate of the undistorted point is the distorted one: multiply kInv with its homogeneous
        // coordinates
        final var uHomXDenorm = kInv.getElementAt(0, 0) * dHomX
                + kInv.getElementAt(0, 1) * dHomY
                + kInv.getElementAt(0, 2) * dHomW;
        final var uHomYDenorm = kInv.getElementAt(1, 0) * dHomX
                + kInv.getElementAt(1, 1) * dHomY
                + kInv.getElementAt(1, 2) * dHomW;
        final var uHomWDenorm = kInv.getElementAt(2, 0) * dHomX
                + kInv.getElementAt(2, 1) * dHomY
                + kInv.getElementAt(2, 2) * dHomW;

        final var origX = uHomXDenorm / uHomWDenorm;
        final var origY = uHomYDenorm / uHomWDenorm;
        var uInhomX = origX;
        var uInhomY = origY;

        // radial distortion magnitude
        var sum = 0.0;
        var prevSum = 0.0;
        for (var iter = 0; iter < maxIters; iter++) {
            // estimate the radial distance
            final var r2 = uInhomX * uInhomX + uInhomY * uInhomY;
            var r = r2;

            sum = 0.0;
            if (kParams != null) {
                for (final var kParam : kParams) {
                    sum += kParam * r;
                    r *= r2;
                }
            }

            uInhomX = origX / (1.0 + sum);
            uInhomY = origY / (1.0 + sum);

            if (Math.abs(prevSum - sum) <= tolerance) {
                break;
            } else {
                prevSum = sum;
            }
        }

        final var dInhomX = dHomX / dHomW;
        final var dInhomY = dHomY / dHomW;

        var centerX = 0.0;
        var centerY = 0.0;
        if (center != null) {
            centerX = center.getInhomX();
            centerY = center.getInhomY();
        }

        uInhomX = (dInhomX + centerX * sum) / (1.0 + sum);
        uInhomY = (dInhomY + centerY * sum) / (1.0 + sum);

        if (!Double.isFinite(uInhomX) || !Double.isFinite(uInhomY)) {
            throw new DistortionException(NON_FINITE_RESULT);
        }

        undistortedPoint.setInhomogeneousCoordinates(uInhomX, uInhomY);
    }

    /**
     * Checks whether a point is the right un-distorted point of a distorted one, that is, the point that distorts
     * to it before the fold of the model.
     * <p>
     * It returns true only if distorting {@code undistortedPoint} gives {@code distortedPoint} within
     * {@code tolerance}, and the segment from the center to {@code undistortedPoint}, normalised with the
     * intrinsic parameters, does not cross the fold of the model (where the distorted radius stops growing).
     * The check is sampled, so a fold narrower than the sampling resolution might be missed.
     * <p>
     * This method does not modify the results of either {@code undistort}, which return wrong points without an
     * exception beyond the fold or when their iteration diverges. Use it to detect them.
     *
     * @param distortedPoint   distorted point.
     * @param undistortedPoint un-distorted point to be checked (e.g. the result of {@code undistort}).
     * @param tolerance        maximum distance, in the units of the points (i.e. pixels), between the distorted
     *                         point and the distortion of the un-distorted one.
     * @return true if the un-distorted point is valid, false otherwise (also if any value is not finite).
     * @throws IllegalArgumentException if tolerance is not positive.
     */
    public boolean isUndistortedPointValid(final Point2D distortedPoint, final Point2D undistortedPoint,
                                           final double tolerance) {
        if (Double.isNaN(tolerance) || tolerance <= 0.0) {
            throw new IllegalArgumentException();
        }

        final var dx = distortedPoint.getInhomX();
        final var dy = distortedPoint.getInhomY();
        final var ux = undistortedPoint.getInhomX();
        final var uy = undistortedPoint.getInhomY();
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || !Double.isFinite(ux) || !Double.isFinite(uy)) {
            return false;
        }

        // distortion of the un-distorted point must be the distorted one
        final var redistorted = new InhomogeneousPoint2D();
        try {
            distort(new InhomogeneousPoint2D(ux, uy), redistorted);
        } catch (final DistortionException e) {
            return false;
        }
        final var distance = Math.hypot(redistorted.getInhomX() - dx, redistorted.getInhomY() - dy);
        if (Double.isNaN(distance) || distance > tolerance) {
            return false;
        }

        // once normalised, the model is purely radial around the center, so the fold is checked along the
        // segment from the origin
        final var nx = kInv.getElementAt(0, 0) * ux + kInv.getElementAt(0, 1) * uy + kInv.getElementAt(0, 2);
        final var ny = kInv.getElementAt(1, 0) * ux + kInv.getElementAt(1, 1) * uy + kInv.getElementAt(1, 2);
        return DistortionNewtonSolver.isConnected(this::evaluateNormalized, 0.0, 0.0, nx, ny);
    }

    /**
     * Indicates whether this instance can distort points.
     * This implementation always returns true.
     *
     * @return true if points can be distorted, false otherwise.
     */
    @Override
    public boolean canDistort() {
        return true;
    }

    /**
     * Indicates whether this instance can un-distort points.
     * This implementation always returns true.
     *
     * @return true if points can be undistorted, false otherwise.
     */
    @Override
    public boolean canUndistort() {
        return true;
    }


    /**
     * Returns kind of distortion.
     *
     * @return kind of distortion.
     */
    @Override
    public DistortionKind getKind() {
        return DistortionKind.BROWN_RADIAL_DISTORTION;
    }

    /**
     * Gets the radial distortion parameters {@code k1, k2, ...}.
     *
     * @return a new array with a copy of the radial distortion parameters, which is empty if there are none.
     */
    @Override
    public double[] getParameters() {
        return kParams != null ? kParams.clone() : new double[0];
    }

    /**
     * Sets the radial distortion parameters {@code k1, k2, ...}. The array is copied.
     *
     * @param parameters radial distortion parameters of any length.
     * @throws IllegalArgumentException if parameters is null.
     */
    @Override
    public void setParameters(final double[] parameters) {
        if (parameters == null) {
            throw new IllegalArgumentException();
        }
        kParams = parameters.clone();
    }

    /**
     * Gets the number of parameters of this distortion, without creating objects.
     *
     * @return number of radial coefficients, zero if none have been set.
     */
    @Override
    public int getNumberOfParameters() {
        return kParams != null ? kParams.length : 0;
    }

    /**
     * Copies the radial coefficients into a range of an array, without creating objects.
     *
     * @param result array where {@link #getNumberOfParameters()} values are stored.
     * @param offset position of the first coefficient in the array.
     * @throws IllegalArgumentException if result is null or the range does not fit in it (result is not modified).
     */
    @Override
    public void parameters(final double[] result, final int offset) {
        final var length = getNumberOfParameters();
        checkRange(result, offset, length);
        if (length > 0) {
            System.arraycopy(kParams, 0, result, offset, length);
        }
    }

    /**
     * Indicates that distorting a point has a closed form expression.
     *
     * @return always true.
     */
    @Override
    public boolean isDistortClosedForm() {
        return true;
    }

    /**
     * Indicates that un-distorting a point is computed iteratively.
     *
     * @return always false.
     */
    @Override
    public boolean isUndistortClosedForm() {
        return false;
    }

    /**
     * Evaluates the distortion and its Jacobian in normalised coordinates, where it is
     * {@code (xd, yd) = (x, y) * (1 + s(r2))} with {@code s(r2) = k1 r2 + k2 r2^2 + ...}.
     *
     * @param x      x coordinate of the normalised un-distorted point.
     * @param y      y coordinate of the normalised un-distorted point.
     * @param result array of at least 6 elements where {@code {xd, yd, dxd/dx, dxd/dy, dyd/dx, dyd/dy}} is
     *               stored.
     */
    private void evaluateNormalized(final double x, final double y, final double[] result) {
        final var r2 = x * x + y * y;
        var sum = 0.0;
        var derivative = 0.0;
        if (kParams != null) {
            var power = 1.0;
            for (var i = 0; i < kParams.length; i++) {
                derivative += (i + 1) * kParams[i] * power;
                power *= r2;
                sum += kParams[i] * power;
            }
        }
        final var scale = 1.0 + sum;
        result[0] = x * scale;
        result[1] = y * scale;
        result[2] = scale + 2.0 * derivative * x * x;
        result[3] = 2.0 * derivative * x * y;
        result[4] = result[3];
        result[5] = scale + 2.0 * derivative * y * y;
    }

    /**
     * Sets intrinsic parameters for members that declare no checked exception.
     *
     * @param center                radial distortion center.
     * @param horizontalFocalLength horizontal focal length expressed in pixels.
     * @param verticalFocalLength   vertical focal length expressed in pixels.
     * @param skew                  skew expressed in pixels.
     * @throws IllegalArgumentException if the values are not valid. The cause is the
     *                                  {@link RadialDistortionException} raised by
     *                                  {@link #setIntrinsic(Point2D, double, double, double)}.
     */
    private void setIntrinsicUnchecked(
            final Point2D center, final double horizontalFocalLength, final double verticalFocalLength,
            final double skew) {
        try {
            setIntrinsic(center, horizontalFocalLength, verticalFocalLength, skew);
        } catch (final RadialDistortionException e) {
            throw new IllegalArgumentException(e);
        }
    }

    /**
     * Indicates whether all the elements of a matrix are finite.
     *
     * @param matrix matrix to be checked.
     * @return true if all elements are finite, false otherwise.
     */
    private static boolean isFinite(final Matrix matrix) {
        for (final var value : matrix.getBuffer()) {
            if (!Double.isFinite(value)) {
                return false;
            }
        }
        return true;
    }
}
