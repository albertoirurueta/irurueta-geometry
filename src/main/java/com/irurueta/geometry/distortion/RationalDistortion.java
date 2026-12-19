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

import java.util.Arrays;

/**
 * Rational lens distortion model, the 8 coefficient model of OpenCV ({@code CALIB_RATIONAL_MODEL}), working in
 * normalised image coordinates.
 * <p>
 * Being {@code r^2 = x^2 + y^2}, the distorted point {@code (x_d, y_d)} of an undistorted point {@code (x, y)} is:
 * <pre>
 * f   = (1 + k1 r^2 + k2 r^4 + k3 r^6) / (1 + k4 r^2 + k5 r^4 + k6 r^6)
 * x_d = x f + 2 p1 x y + p2 (r^2 + 2 x^2)
 * y_d = y f + p1 (r^2 + 2 y^2) + 2 p2 x y
 * </pre>
 * Parameters are stored in the order {@code k1, k2, p1, p2, k3, k4, k5, k6}, which is the order used by OpenCV, so
 * coefficients read from that tool can be passed as they are. With {@code k4 = k5 = k6 = 0} this model is the
 * {@link DistortionKind#BROWN_CONRADY_DISTORTION} model, and with all parameters equal to zero there is no
 * distortion.
 * <p>
 * Validity range: the denominator of {@code f} must be positive. Distorting a point where it is not positive
 * throws a {@link DistortionException}. Un-distortion is only unique up to the fold of the model, where the
 * determinant of the Jacobian of the distortion stops being positive; beyond it a {@link DistortionException} is
 * raised.
 * <p>
 * Distortion is computed in closed form. Un-distortion is iterative (Newton iterations using the analytic
 * Jacobian, started at the distorted point and, when that start is not on the branch of the origin, a continuation
 * from the origin). Only the point of the branch connected to the origin is returned, and a
 * {@link DistortionException} is thrown when the distorted point is beyond the fold or the pole of the model. It takes the maximum number of iterations and the tolerance
 * of the residual in normalised coordinates, by default {@link #DEFAULT_MAX_ITERS} and
 * {@link #DEFAULT_TOLERANCE}.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-rational.html">Lens distortion: rational model</a>.
 */
public final class RationalDistortion extends NormalizedDistortion {

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Number of parameters of this model.
     */
    private static final int NUM_PARAMETERS = 8;

    /**
     * Radial coefficient of the numerator of the order 2.
     */
    private double k1;

    /**
     * Radial coefficient of the numerator of the order 4.
     */
    private double k2;

    /**
     * First tangential coefficient.
     */
    private double p1;

    /**
     * Second tangential coefficient.
     */
    private double p2;

    /**
     * Radial coefficient of the numerator of the order 6.
     */
    private double k3;

    /**
     * Radial coefficient of the denominator of the order 2.
     */
    private double k4;

    /**
     * Radial coefficient of the denominator of the order 4.
     */
    private double k5;

    /**
     * Radial coefficient of the denominator of the order 6.
     */
    private double k6;

    /**
     * Constructor. All parameters are zero, so there is no distortion.
     */
    public RationalDistortion() {
        super(DistortionKind.RATIONAL_DISTORTION, new double[NUM_PARAMETERS]);
    }

    /**
     * Constructor.
     *
     * @param k1 radial coefficient of the numerator of the order 2.
     * @param k2 radial coefficient of the numerator of the order 4.
     * @param p1 first tangential coefficient.
     * @param p2 second tangential coefficient.
     * @param k3 radial coefficient of the numerator of the order 6.
     * @param k4 radial coefficient of the denominator of the order 2.
     * @param k5 radial coefficient of the denominator of the order 4.
     * @param k6 radial coefficient of the denominator of the order 6.
     * @throws IllegalArgumentException if any value is not finite.
     */
    public RationalDistortion(final double k1, final double k2, final double p1, final double p2, final double k3,
                              final double k4, final double k5, final double k6) {
        this(new double[]{k1, k2, p1, p2, k3, k4, k5, k6});
    }

    /**
     * Constructor.
     *
     * @param parameters parameters in the order {@code k1, k2, p1, p2, k3, k4, k5, k6}.
     * @throws IllegalArgumentException if parameters is null, its length is not 8 or any value is not finite.
     */
    public RationalDistortion(final double[] parameters) {
        super(DistortionKind.RATIONAL_DISTORTION, parameters);
    }

    /**
     * Copy constructor.
     *
     * @param other instance to copy from.
     * @throws NullPointerException if provided instance is {@code null}.
     */
    public RationalDistortion(final RationalDistortion other) {
        this();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public RationalDistortion copy() {
        return new RationalDistortion(this);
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
        final var source = (RationalDistortion) other;
        k1 = source.k1;
        k2 = source.k2;
        p1 = source.p1;
        p2 = source.p2;
        k3 = source.k3;
        k4 = source.k4;
        k5 = source.k5;
        k6 = source.k6;
    }

    /**
     * Gets the radial coefficient of the numerator of the order 2.
     *
     * @return k1.
     */
    public double getK1() {
        return k1;
    }

    /**
     * Sets the radial coefficient of the numerator of the order 2.
     *
     * @param k1 k1.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK1(final double k1) {
        setParameter(0, k1);
    }

    /**
     * Gets the radial coefficient of the numerator of the order 4.
     *
     * @return k2.
     */
    public double getK2() {
        return k2;
    }

    /**
     * Sets the radial coefficient of the numerator of the order 4.
     *
     * @param k2 k2.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK2(final double k2) {
        setParameter(1, k2);
    }

    /**
     * Gets the first tangential coefficient.
     *
     * @return p1.
     */
    public double getP1() {
        return p1;
    }

    /**
     * Sets the first tangential coefficient.
     *
     * @param p1 p1.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setP1(final double p1) {
        setParameter(2, p1);
    }

    /**
     * Gets the second tangential coefficient.
     *
     * @return p2.
     */
    public double getP2() {
        return p2;
    }

    /**
     * Sets the second tangential coefficient.
     *
     * @param p2 p2.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setP2(final double p2) {
        setParameter(3, p2);
    }

    /**
     * Gets the radial coefficient of the numerator of the order 6.
     *
     * @return k3.
     */
    public double getK3() {
        return k3;
    }

    /**
     * Sets the radial coefficient of the numerator of the order 6.
     *
     * @param k3 k3.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK3(final double k3) {
        setParameter(4, k3);
    }

    /**
     * Gets the radial coefficient of the denominator of the order 2.
     *
     * @return k4.
     */
    public double getK4() {
        return k4;
    }

    /**
     * Sets the radial coefficient of the denominator of the order 2.
     *
     * @param k4 k4.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK4(final double k4) {
        setParameter(5, k4);
    }

    /**
     * Gets the radial coefficient of the denominator of the order 4.
     *
     * @return k5.
     */
    public double getK5() {
        return k5;
    }

    /**
     * Sets the radial coefficient of the denominator of the order 4.
     *
     * @param k5 k5.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK5(final double k5) {
        setParameter(6, k5);
    }

    /**
     * Gets the radial coefficient of the denominator of the order 6.
     *
     * @return k6.
     */
    public double getK6() {
        return k6;
    }

    /**
     * Sets the radial coefficient of the denominator of the order 6.
     *
     * @param k6 k6.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK6(final double k6) {
        setParameter(7, k6);
    }

    /**
     * Sets the parameters of this distortion. The array is copied.
     *
     * @param parameters parameters in the order {@code k1, k2, p1, p2, k3, k4, k5, k6}.
     * @throws IllegalArgumentException if parameters is null, its length is not 8 or any value is not finite.
     */
    @Override
    public void setParameters(final double[] parameters) {
        super.setParameters(parameters);
        k1 = parameters[0];
        k2 = parameters[1];
        p1 = parameters[2];
        p2 = parameters[3];
        k3 = parameters[4];
        k4 = parameters[5];
        k5 = parameters[6];
        k6 = parameters[7];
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
     * @throws DistortionException if the denominator of the radial factor is not positive.
     */
    @Override
    protected void distort(final double x, final double y, final double[] result) throws DistortionException {
        final var r2 = x * x + y * y;
        final var r4 = r2 * r2;
        final var r6 = r4 * r2;
        final var denominator = 1.0 + k4 * r2 + k5 * r4 + k6 * r6;
        if (Double.isNaN(denominator) || denominator <= 0.0) {
            throw new DistortionException("Denominator of rational distortion is not positive");
        }
        final var f = (1.0 + k1 * r2 + k2 * r4 + k3 * r6) / denominator;
        result[0] = x * f + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        result[1] = y * f + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
    }

    /**
     * Un-distorts a point in normalised coordinates using Newton iterations with a continuation
     * from the origin when needed.
     *
     * @param x         x coordinate of the distorted point.
     * @param y         y coordinate of the distorted point.
     * @param maxIters  maximum number of iterations.
     * @param tolerance tolerance of the residual.
     * @param result    array of at least 2 elements where the undistorted coordinates are stored.
     * @throws DistortionException if there is no convergence or the point is beyond the fold of the model.
     */
    @Override
    protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                             final double[] result) throws DistortionException {
        DistortionNewtonSolver.solve(this::evaluate, x, y, maxIters, tolerance, result);
    }

    /**
     * Sets a single parameter, validating it.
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
     * Evaluates the distortion and its Jacobian. Values are NaN where the denominator is not positive, so the
     * solver fails.
     *
     * @param x      x coordinate of the undistorted point.
     * @param y      y coordinate of the undistorted point.
     * @param result array of 6 elements where {@code {xd, yd, dxd/dx, dxd/dy, dyd/dx, dyd/dy}} is stored.
     */
    private void evaluate(final double x, final double y, final double[] result) {
        final var r2 = x * x + y * y;
        final var r4 = r2 * r2;
        final var r6 = r4 * r2;
        final var numerator = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
        final var denominator = 1.0 + k4 * r2 + k5 * r4 + k6 * r6;
        if (Double.isNaN(denominator) || denominator <= 0.0) {
            Arrays.fill(result, Double.NaN);
            return;
        }
        final var dNumerator = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4;
        final var dDenominator = k4 + 2.0 * k5 * r2 + 3.0 * k6 * r4;
        final var f = numerator / denominator;
        // derivative of f with respect to r^2
        final var df = (dNumerator * denominator - numerator * dDenominator) / (denominator * denominator);

        result[0] = x * f + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        result[1] = y * f + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        result[2] = f + 2.0 * x * x * df + 2.0 * p1 * y + 6.0 * p2 * x;
        result[3] = 2.0 * x * y * df + 2.0 * p1 * x + 2.0 * p2 * y;
        result[4] = 2.0 * x * y * df + 2.0 * p1 * x + 2.0 * p2 * y;
        result[5] = f + 2.0 * y * y * df + 6.0 * p1 * y + 2.0 * p2 * x;
    }
}
