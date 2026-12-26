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
package com.irurueta.geometry.distortion;

import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.roots.BrentSingleRootEstimator;
import com.irurueta.numerical.roots.SafeNewtonRaphsonSingleRootEstimator;

/**
 * Kannala-Brandt fisheye distortion, in normalised image coordinates (unit focal length and principal point at
 * the origin).
 * <p>
 * With {@code r^2 = x^2 + y^2} and {@code theta = atan(r)} the angle between the viewing ray and the optical
 * axis, an undistorted point {@code (x, y)} is mapped to the distorted point {@code (x_d, y_d)} using:
 * <pre>
 *     theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)
 *     x_d = x theta_d / r
 *     y_d = y theta_d / r
 * </pre>
 * The map is the identity at {@code r = 0}.
 * <p>
 * Parameters are stored and returned in the order {@code k1, k2, k3, k4}. A distortion with all parameters
 * equal to zero is not the identity: it is the equidistant fisheye projection {@code theta_d = theta}. This is
 * the model of {@code cv::fisheye} in OpenCV (where {@code theta_d} is the distorted radius) and of the
 * {@code OPENCV_FISHEYE} camera model of COLMAP.
 * <p>
 * Validity range: the model describes points in front of the camera, that is, {@code theta} in
 * {@code [0, pi/2)}. A distorted radius {@code theta_d} that is not reached by any {@code theta} below
 * {@code pi/2} cannot come from a point of a plane in normalised coordinates, and un-distorting it raises a
 * {@link DistortionException}. The coefficients of narrower lenses often make {@code theta_d} decrease before
 * {@code pi/2}. The inverse is then only defined up to the angle where {@code theta_d} reaches its first maximum:
 * distorted radii above that maximum raise a {@link DistortionException}, and the rest are un-distorted to the
 * smallest angle that produces them.
 * <p>
 * Limitation beyond the fold: the image of a point beyond the maximum of {@code theta_d} may also be the image of
 * a point inside it, and nothing in the distorted point tells them apart, so the inner one is returned. For
 * instance, with {@code k1 = -0.9} and the rest of the parameters zero, the point {@code (0.8, 0)} is beyond the
 * fold and is distorted to {@code (0.39827, 0)}, which is also the image of {@code (0.5993, 0)}: un-distorting it
 * returns {@code 0.5993}. Hence {@code undistort(distort(p))} is not {@code p} for points beyond the fold. This is
 * intentional and the behaviour is not changed.
 * <p>
 * Distortion is computed in closed form. Un-distortion is iterative: {@code theta} is the root in
 * {@code [0, theta_max]} (the increasing range described above) of {@code theta (1 + k1 theta^2 + ...) - theta_d}, found with a
 * {@link SafeNewtonRaphsonSingleRootEstimator} that uses the analytic derivative, and then
 * {@code x = tan(theta) x_d / theta_d}, where {@code theta_d} is the distance of the distorted point to the
 * origin. The tolerance is the one of the estimator, applied to the change of {@code theta} between iterations.
 * The maximum number of iterations has no effect, because the estimator has its own limit
 * ({@link SafeNewtonRaphsonSingleRootEstimator#MAXIT}).
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-kannala-brandt.html">Lens distortion: Kannala-Brandt fisheye model</a>.
 */
public class KannalaBrandtDistortion extends NormalizedDistortion {

    /**
     * Number of parameters of this distortion.
     */
    private static final int NUM_PARAMETERS = 4;

    /**
     * Number of samples of the derivative of the distorted angle used to find where it stops increasing.
     */
    private static final int MAX_ANGLE_SAMPLES = 256;

    /**
     * Tolerance of the angle where the distorted angle stops increasing.
     */
    private static final double MAX_ANGLE_TOLERANCE = 1e-12;

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Index of the parameter k1.
     */
    private static final int K1_INDEX = 0;

    /**
     * Index of the parameter k2.
     */
    private static final int K2_INDEX = 1;

    /**
     * Index of the parameter k3.
     */
    private static final int K3_INDEX = 2;

    /**
     * Index of the parameter k4.
     */
    private static final int K4_INDEX = 3;

    /**
     * Coefficient of the term of order 3. It is assigned when parameters are set, which happens in the super class
     * constructor, so it must not have an initializer.
     */
    private double k1;

    /**
     * Coefficient of the term of order 5. See {@link #k1}.
     */
    private double k2;

    /**
     * Coefficient of the term of order 7. See {@link #k1}.
     */
    private double k3;

    /**
     * Coefficient of the term of order 9. See {@link #k1}.
     */
    private double k4;

    /**
     * Largest angle, up to {@code pi/2}, below which the distorted angle is strictly increasing.
     */
    private double maxAngle;

    /**
     * Root estimator of the maximum angle, created when it is first needed and reused afterwards so that setting
     * parameters creates no objects.
     */
    private transient BrentSingleRootEstimator maxAngleEstimator;

    /**
     * Constructor. All parameters are zero (equidistant projection).
     */
    public KannalaBrandtDistortion() {
        super(DistortionKind.KANNALA_BRANDT_DISTORTION, new double[NUM_PARAMETERS]);
    }

    /**
     * Constructor.
     *
     * @param k1 coefficient of {@code theta^3}.
     * @param k2 coefficient of {@code theta^5}.
     * @param k3 coefficient of {@code theta^7}.
     * @param k4 coefficient of {@code theta^9}.
     * @throws IllegalArgumentException if any value is not finite.
     */
    public KannalaBrandtDistortion(final double k1, final double k2, final double k3, final double k4) {
        super(DistortionKind.KANNALA_BRANDT_DISTORTION, new double[]{k1, k2, k3, k4});
    }

    /**
     * Constructor.
     *
     * @param parameters parameters in the order {@code k1, k2, k3, k4}. The array is copied.
     * @throws IllegalArgumentException if parameters is null, its length is not 4 or any value is not finite.
     */
    public KannalaBrandtDistortion(final double[] parameters) {
        super(DistortionKind.KANNALA_BRANDT_DISTORTION, parameters);
    }

    /**
     * Copy constructor.
     *
     * @param other instance to copy from.
     * @throws NullPointerException if provided instance is {@code null}.
     */
    public KannalaBrandtDistortion(final KannalaBrandtDistortion other) {
        this();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public KannalaBrandtDistortion copy() {
        return new KannalaBrandtDistortion(this);
    }

    /**
     * Replaces the whole state of this instance with the state of provided instance, cached values included.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if provided instance is {@code null}.
     * @throws IllegalArgumentException if provided instance is not of the same concrete class as this instance
     *                                  (this instance is left unmodified).
     */
    @Override
    public void copyFrom(final Distortion other) {
        super.copyFrom(other);
        final var source = (KannalaBrandtDistortion) other;
        k1 = source.k1;
        k2 = source.k2;
        k3 = source.k3;
        k4 = source.k4;
        maxAngle = source.maxAngle;
    }

    /**
     * Gets the coefficient of {@code theta^3}.
     *
     * @return coefficient k1.
     */
    public double getK1() {
        return k1;
    }

    /**
     * Sets the coefficient of {@code theta^3}.
     *
     * @param k1 coefficient k1.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK1(final double k1) {
        setParameter(K1_INDEX, k1);
    }

    /**
     * Gets the coefficient of {@code theta^5}.
     *
     * @return coefficient k2.
     */
    public double getK2() {
        return k2;
    }

    /**
     * Sets the coefficient of {@code theta^5}.
     *
     * @param k2 coefficient k2.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK2(final double k2) {
        setParameter(K2_INDEX, k2);
    }

    /**
     * Gets the coefficient of {@code theta^7}.
     *
     * @return coefficient k3.
     */
    public double getK3() {
        return k3;
    }

    /**
     * Sets the coefficient of {@code theta^7}.
     *
     * @param k3 coefficient k3.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK3(final double k3) {
        setParameter(K3_INDEX, k3);
    }

    /**
     * Gets the coefficient of {@code theta^9}.
     *
     * @return coefficient k4.
     */
    public double getK4() {
        return k4;
    }

    /**
     * Sets the coefficient of {@code theta^9}.
     *
     * @param k4 coefficient k4.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK4(final double k4) {
        setParameter(K4_INDEX, k4);
    }

    /**
     * Sets the parameters of this distortion. The array is copied.
     *
     * @param parameters parameters in the order {@code k1, k2, k3, k4}.
     * @throws IllegalArgumentException if parameters is null, its length is not 4 or any value is not finite.
     */
    @Override
    public final void setParameters(final double[] parameters) {
        super.setParameters(parameters);
        // super class has already validated the array, so it is safe to read it
        k1 = parameters[K1_INDEX];
        k2 = parameters[K2_INDEX];
        k3 = parameters[K3_INDEX];
        k4 = parameters[K4_INDEX];
        maxAngle = computeMaxAngle();
    }

    /**
     * Indicates that distortion is computed in closed form.
     *
     * @return always true.
     */
    @Override
    public boolean isDistortClosedForm() {
        return true;
    }

    /**
     * Indicates that un-distortion is iterative.
     *
     * @return always false.
     */
    @Override
    public boolean isUndistortClosedForm() {
        return false;
    }

    /**
     * Distorts a point in normalised coordinates.
     *
     * @param x      x coordinate of the undistorted point.
     * @param y      y coordinate of the undistorted point.
     * @param result array of at least 2 elements where the distorted coordinates are stored.
     * @throws DistortionException if the point is not finite.
     */
    @Override
    protected void distort(final double x, final double y, final double[] result) throws DistortionException {
        final var r = Math.hypot(x, y);
        if (!Double.isFinite(r)) {
            throw new DistortionException();
        }
        if (r == 0.0) {
            result[0] = x;
            result[1] = y;
            return;
        }

        final var scale = distortedAngle(Math.atan(r)) / r;
        result[0] = x * scale;
        result[1] = y * scale;
    }

    /**
     * Un-distorts a point in normalised coordinates.
     * <p>
     * If the distorted point is the image of several points (the undistorted point is beyond the fold of the
     * model), the point with the smallest angle is returned, so {@code undistort(distort(p))} is not {@code p} for
     * such points. For example, with {@code k1 = -0.9} the image {@code 0.39827} of {@code 0.8} is un-distorted to
     * {@code 0.5993}. Radii above the maximum of the distorted angle throw a {@link DistortionException}.
     *
     * @param x         x coordinate of the distorted point.
     * @param y         y coordinate of the distorted point.
     * @param maxIters  ignored, because the root estimator has its own limit of iterations.
     * @param tolerance tolerance of the root estimator, applied to the change of {@code theta}.
     * @param result    array of at least 2 elements where the undistorted coordinates are stored.
     * @throws DistortionException if the point is not finite, or its distance to the origin is not the image of
     *                             any angle below {@code pi/2}, or the root estimation failed.
     */
    @Override
    protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                             final double[] result) throws DistortionException {
        final var thetaD = Math.hypot(x, y);
        if (!Double.isFinite(thetaD)) {
            throw new DistortionException();
        }
        if (thetaD == 0.0) {
            result[0] = x;
            result[1] = y;
            return;
        }

        final var theta = solveTheta(thetaD, tolerance);
        final var scale = Math.tan(theta) / thetaD;
        result[0] = x * scale;
        result[1] = y * scale;
    }

    /**
     * Sets a single parameter.
     *
     * @param index index of the parameter.
     * @param value value of the parameter.
     * @throws IllegalArgumentException if the value is not finite.
     */
    private void setParameter(final int index, final double value) {
        final var parameters = getParameters();
        parameters[index] = value;
        setParameters(parameters);
    }

    /**
     * Computes {@code theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)}.
     *
     * @param theta angle between the viewing ray and the optical axis.
     * @return distorted angle.
     */
    private double distortedAngle(final double theta) {
        final var theta2 = theta * theta;
        return theta * (1.0 + theta2 * (k1 + theta2 * (k2 + theta2 * (k3 + theta2 * k4))));
    }

    /**
     * Computes the derivative of {@link #distortedAngle(double)} with respect to theta.
     *
     * @param theta angle between the viewing ray and the optical axis.
     * @return derivative of the distorted angle.
     */
    private double distortedAngleDerivative(final double theta) {
        final var theta2 = theta * theta;
        return 1.0 + theta2 * (3.0 * k1 + theta2 * (5.0 * k2 + theta2 * (7.0 * k3 + theta2 * 9.0 * k4)));
    }

    /**
     * Computes the largest angle, up to {@code pi/2}, below which the distorted angle is strictly increasing.
     * The derivative is one at the origin, so it is sampled to find its first change of sign, which is then refined.
     *
     * @return largest angle of the increasing range.
     */
    private double computeMaxAngle() {
        final var halfPi = Math.PI / 2.0;
        var previous = 0.0;
        for (var i = 1; i <= MAX_ANGLE_SAMPLES; i++) {
            final var angle = halfPi * i / MAX_ANGLE_SAMPLES;
            if (distortedAngleDerivative(angle) <= 0.0) {
                try {
                    return findMaxAngle(previous, angle);
                } catch (final NumericalException e) {
                    // the derivative is known to be positive up to the previous sample. The estimator is discarded
                    // since it might have been left locked
                    maxAngleEstimator = null;
                    return previous;
                }
            }
            previous = angle;
        }
        return halfPi;
    }

    /**
     * Finds the root of the derivative of the distorted angle within a bracket.
     *
     * @param min start of the bracket.
     * @param max end of the bracket.
     * @return the root.
     * @throws NumericalException if the estimation fails.
     */
    private double findMaxAngle(final double min, final double max) throws NumericalException {
        if (maxAngleEstimator == null) {
            maxAngleEstimator = new BrentSingleRootEstimator(this::distortedAngleDerivative, min, max,
                    MAX_ANGLE_TOLERANCE);
        } else {
            maxAngleEstimator.setBracket(min, max);
        }
        maxAngleEstimator.estimate();
        return maxAngleEstimator.getRoot();
    }

    /**
     * Finds the angle in {@code [0, pi/2)} whose distorted angle is the provided one.
     *
     * @param thetaD    distorted angle, which is the distance of the distorted point to the origin.
     * @param tolerance tolerance of the root estimator.
     * @return angle between the viewing ray and the optical axis.
     * @throws DistortionException if there is no root below {@code pi/2} or the estimation failed.
     */
    private double solveTheta(final double thetaD, final double tolerance) throws DistortionException {
        try {
            final var estimator = new SafeNewtonRaphsonSingleRootEstimator(
                    point -> distortedAngle(point) - thetaD, this::distortedAngleDerivative, 0.0, maxAngle,
                    tolerance);
            estimator.estimate();
            final var theta = estimator.getRoot();
            if (theta >= Math.PI / 2.0) {
                throw new DistortionException();
            }
            return theta;
        } catch (final NumericalException e) {
            throw new DistortionException(e);
        }
    }
}
