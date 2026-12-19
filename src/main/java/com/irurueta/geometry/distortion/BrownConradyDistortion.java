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

/**
 * Brown-Conrady distortion model, with three radial and two tangential coefficients, working in normalised image
 * coordinates (unit focal length, principal point at the origin).
 * <p>
 * With {@code r^2 = x^2 + y^2} and {@code f = 1 + k1 r^2 + k2 r^4 + k3 r^6}, an undistorted point
 * {@code (x, y)} is mapped to the distorted point:
 * <pre>
 * x_d = x f + 2 p1 x y + p2 (r^2 + 2 x^2)
 * y_d = y f + p1 (r^2 + 2 y^2) + 2 p2 x y
 * </pre>
 * Parameters are ordered as in OpenCV and COLMAP: {@code k1, k2, p1, p2, k3} (see
 * {@link DistortionKind#BROWN_CONRADY_DISTORTION}). All zeros means no distortion.
 * <p>
 * Validity range: the map is invertible while its Jacobian determinant is positive, which holds for the usual field
 * of view of a lens (roughly {@code r <= 1} for moderate coefficients). Beyond the fold of the model the inverse is
 * not unique and un-distortion fails with a {@link DistortionException}.
 * <p>
 * This is the model of OpenCV ({@code projectPoints}, {@code undistortPoints}), COLMAP ({@code OPENCV}
 * cameras with {@code k3 = 0}, {@code RADIAL} when {@code p1 = p2 = 0}), Bundler, NVM and Meshroom
 * radial models.
 * <p>
 * Distortion is closed form. Un-distortion is iterative: a Newton method with the analytic Jacobian, started at the distorted point and, when
 * that start is not on the branch of the origin, followed by a continuation from the origin. Only the point of the
 * branch connected to the origin is returned; a {@link DistortionException} is thrown when the distorted point is
 * beyond the fold of the model.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-brown-conrady.html">Lens distortion: Brown-Conrady model</a>.
 */
public class BrownConradyDistortion extends NormalizedDistortion {

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Index of the first radial coefficient.
     */
    private static final int K1_INDEX = 0;

    /**
     * Index of the second radial coefficient.
     */
    private static final int K2_INDEX = 1;

    /**
     * Index of the first tangential coefficient.
     */
    private static final int P1_INDEX = 2;

    /**
     * Index of the second tangential coefficient.
     */
    private static final int P2_INDEX = 3;

    /**
     * Index of the third radial coefficient.
     */
    private static final int K3_INDEX = 4;

    /**
     * Constructor. All parameters are zero, so there is no distortion.
     */
    public BrownConradyDistortion() {
        super(DistortionKind.BROWN_CONRADY_DISTORTION, new double[DistortionKind.BROWN_CONRADY_DISTORTION
                .getNumParameters()]);
    }

    /**
     * Constructor.
     *
     * @param k1 first radial coefficient.
     * @param k2 second radial coefficient.
     * @param p1 first tangential coefficient.
     * @param p2 second tangential coefficient.
     * @param k3 third radial coefficient.
     * @throws IllegalArgumentException if any value is not finite.
     */
    public BrownConradyDistortion(final double k1, final double k2, final double p1, final double p2,
                                  final double k3) {
        super(DistortionKind.BROWN_CONRADY_DISTORTION, new double[]{k1, k2, p1, p2, k3});
    }

    /**
     * Constructor.
     *
     * @param parameters parameters ordered as {@code k1, k2, p1, p2, k3}.
     * @throws IllegalArgumentException if parameters is null, its length is not 5 or any value is not finite.
     */
    public BrownConradyDistortion(final double[] parameters) {
        super(DistortionKind.BROWN_CONRADY_DISTORTION, parameters);
    }

    /**
     * Copy constructor.
     *
     * @param other instance to copy from.
     * @throws NullPointerException if provided instance is {@code null}.
     */
    public BrownConradyDistortion(final BrownConradyDistortion other) {
        this();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public BrownConradyDistortion copy() {
        return new BrownConradyDistortion(this);
    }

    /**
     * Gets the first radial coefficient.
     *
     * @return first radial coefficient.
     */
    public double getK1() {
        return getInternalParameters()[K1_INDEX];
    }

    /**
     * Sets the first radial coefficient.
     *
     * @param k1 first radial coefficient.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK1(final double k1) {
        setParameter(K1_INDEX, k1);
    }

    /**
     * Gets the second radial coefficient.
     *
     * @return second radial coefficient.
     */
    public double getK2() {
        return getInternalParameters()[K2_INDEX];
    }

    /**
     * Sets the second radial coefficient.
     *
     * @param k2 second radial coefficient.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK2(final double k2) {
        setParameter(K2_INDEX, k2);
    }

    /**
     * Gets the first tangential coefficient.
     *
     * @return first tangential coefficient.
     */
    public double getP1() {
        return getInternalParameters()[P1_INDEX];
    }

    /**
     * Sets the first tangential coefficient.
     *
     * @param p1 first tangential coefficient.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setP1(final double p1) {
        setParameter(P1_INDEX, p1);
    }

    /**
     * Gets the second tangential coefficient.
     *
     * @return second tangential coefficient.
     */
    public double getP2() {
        return getInternalParameters()[P2_INDEX];
    }

    /**
     * Sets the second tangential coefficient.
     *
     * @param p2 second tangential coefficient.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setP2(final double p2) {
        setParameter(P2_INDEX, p2);
    }

    /**
     * Gets the third radial coefficient.
     *
     * @return third radial coefficient.
     */
    public double getK3() {
        return getInternalParameters()[K3_INDEX];
    }

    /**
     * Sets the third radial coefficient.
     *
     * @param k3 third radial coefficient.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK3(final double k3) {
        setParameter(K3_INDEX, k3);
    }

    /**
     * Indicates that distortion is computed with a closed form expression.
     *
     * @return always true.
     */
    @Override
    public boolean isDistortClosedForm() {
        return true;
    }

    /**
     * Indicates that un-distortion is computed iteratively.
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
     */
    @Override
    protected void distort(final double x, final double y, final double[] result) {
        evaluate(getInternalParameters(), x, y, result);
    }

    /**
     * Un-distorts a point in normalised coordinates using a Newton method with the analytic Jacobian
     * and a continuation from the origin when needed.
     *
     * @param x         x coordinate of the distorted point.
     * @param y         y coordinate of the distorted point.
     * @param maxIters  maximum number of iterations.
     * @param tolerance tolerance of the residual.
     * @param result    array of at least 2 elements where the undistorted coordinates are stored.
     * @throws DistortionException if the point is beyond the fold of the model or iterations do not converge.
     */
    @Override
    protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                             final double[] result) throws DistortionException {
        final var params = getInternalParameters();
        DistortionNewtonSolver.solve((px, py, out) -> evaluate(params, px, py, out), x, y, maxIters, tolerance,
                result);
    }

    /**
     * Sets a single parameter.
     *
     * @param index index of the parameter.
     * @param value new value.
     * @throws IllegalArgumentException if the value is not finite.
     */
    private void setParameter(final int index, final double value) {
        final var params = getParameters();
        params[index] = value;
        setParameters(params);
    }

    /**
     * Evaluates the distortion and its Jacobian.
     *
     * @param params parameters ordered as {@code k1, k2, p1, p2, k3}.
     * @param x      x coordinate of the undistorted point.
     * @param y      y coordinate of the undistorted point.
     * @param result array of at least 2 elements (6 to also get the Jacobian) where
     *               {@code {xd, yd, dxd/dx, dxd/dy, dyd/dx, dyd/dy}} is stored.
     */
    private static void evaluate(final double[] params, final double x, final double y, final double[] result) {
        final var k1 = params[K1_INDEX];
        final var k2 = params[K2_INDEX];
        final var p1 = params[P1_INDEX];
        final var p2 = params[P2_INDEX];
        final var k3 = params[K3_INDEX];

        final var xx = x * x;
        final var yy = y * y;
        final var xy = x * y;
        final var r2 = xx + yy;
        final var f = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
        // derivative of f with respect to r^2
        final var g = k1 + r2 * (2.0 * k2 + 3.0 * r2 * k3);

        result[0] = x * f + 2.0 * p1 * xy + p2 * (r2 + 2.0 * xx);
        result[1] = y * f + p1 * (r2 + 2.0 * yy) + 2.0 * p2 * xy;
        if (result.length >= 6) {
            final var cross = 2.0 * xy * g + 2.0 * p1 * x + 2.0 * p2 * y;
            result[2] = f + 2.0 * xx * g + 2.0 * p1 * y + 6.0 * p2 * x;
            result[3] = cross;
            result[4] = cross;
            result[5] = f + 2.0 * yy * g + 6.0 * p1 * y + 2.0 * p2 * x;
        }
    }
}
