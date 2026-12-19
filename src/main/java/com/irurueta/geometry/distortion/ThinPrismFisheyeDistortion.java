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
 * Thin prism fisheye distortion, as used by COLMAP ({@code THIN_PRISM_FISHEYE}).
 * <p>
 * Works in normalised image coordinates (unit focal length and principal point at the origin). With
 * {@code r^2 = x^2 + y^2} and {@code theta = atan(r)}, a point {@code (x, y)} is first mapped to the fisheye plane
 * {@code (u, v) = (theta x / r, theta y / r)} (the identity at the origin). Then, with {@code t^2 = u^2 + v^2} and
 * {@code f = 1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8}, the distorted point is:
 * <pre>
 * x_d = u f + 2 p1 u v + p2 (t^2 + 2 u^2) + sx1 t^2
 * y_d = v f + p1 (t^2 + 2 v^2) + 2 p2 u v + sy1 t^2
 * </pre>
 * Parameters are stored in this order: {@code k1, k2, p1, p2, k3, k4, sx1, sy1}, as in COLMAP. With
 * {@code p1 = p2 = sx1 = sy1 = 0} this model equals {@link KannalaBrandtDistortion} with {@code k1, k2, k3, k4}.
 * <p>
 * Validity range: points of the plane in front of the camera, which map to {@code t < pi/2}. Un-distortion of a
 * point whose {@code t >= pi/2} throws {@link DistortionException}, as it is outside of the field of view of a
 * plane in normalised coordinates, and so does a point beyond the fold of the model, where the inverse is not
 * unique.
 * <p>
 * Distortion has a closed form expression. Un-distortion is iterative: a Newton solver is run in the
 * {@code (u, v)} plane with the analytic Jacobian (started at the distorted point and, when that start is not on the
 * branch of the origin, followed by a continuation from the origin), and then {@code x = tan(t) u / t}. Only the
 * point of the branch connected to the origin is returned; a {@link DistortionException} is thrown otherwise.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread for
 * performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-thin-prism-fisheye.html">Lens distortion: thin prism fisheye model</a>.
 */
public class ThinPrismFisheyeDistortion extends NormalizedDistortion {

    /**
     * Number of parameters of this model.
     */
    private static final int NUM_PARAMETERS = 8;

    /**
     * Index of {@code k1} in the array of parameters.
     */
    private static final int K1_INDEX = 0;

    /**
     * Index of {@code k2} in the array of parameters.
     */
    private static final int K2_INDEX = 1;

    /**
     * Index of {@code p1} in the array of parameters.
     */
    private static final int P1_INDEX = 2;

    /**
     * Index of {@code p2} in the array of parameters.
     */
    private static final int P2_INDEX = 3;

    /**
     * Index of {@code k3} in the array of parameters.
     */
    private static final int K3_INDEX = 4;

    /**
     * Index of {@code k4} in the array of parameters.
     */
    private static final int K4_INDEX = 5;

    /**
     * Index of {@code sx1} in the array of parameters.
     */
    private static final int SX1_INDEX = 6;

    /**
     * Index of {@code sy1} in the array of parameters.
     */
    private static final int SY1_INDEX = 7;

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Constructor. All parameters are zero, so no distortion is applied beyond mapping points to the fisheye
     * plane.
     */
    public ThinPrismFisheyeDistortion() {
        this(new double[NUM_PARAMETERS]);
    }

    /**
     * Constructor.
     *
     * @param k1 first radial coefficient.
     * @param k2 second radial coefficient.
     * @param p1 first tangential coefficient.
     * @param p2 second tangential coefficient.
     * @param k3 third radial coefficient.
     * @param k4 fourth radial coefficient.
     * @param sx1 thin prism coefficient of the x coordinate.
     * @param sy1 thin prism coefficient of the y coordinate.
     * @throws IllegalArgumentException if any value is not finite.
     */
    public ThinPrismFisheyeDistortion(
            final double k1, final double k2, final double p1, final double p2,
            final double k3, final double k4, final double sx1, final double sy1) {
        this(new double[]{k1, k2, p1, p2, k3, k4, sx1, sy1});
    }

    /**
     * Constructor.
     *
     * @param parameters parameters in the order {@code k1, k2, p1, p2, k3, k4, sx1, sy1}.
     * @throws IllegalArgumentException if parameters is null, its length is not 8 or any value is not finite.
     */
    public ThinPrismFisheyeDistortion(final double[] parameters) {
        super(DistortionKind.THIN_PRISM_FISHEYE_DISTORTION, parameters);
    }

    /**
     * Copy constructor.
     *
     * @param other instance to copy from.
     * @throws NullPointerException if provided instance is {@code null}.
     */
    public ThinPrismFisheyeDistortion(final ThinPrismFisheyeDistortion other) {
        this();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public ThinPrismFisheyeDistortion copy() {
        return new ThinPrismFisheyeDistortion(this);
    }

    /**
     * Gets the first radial coefficient {@code k1}.
     *
     * @return {@code k1}.
     */
    public double getK1() {
        return getInternalParameters()[K1_INDEX];
    }

    /**
     * Sets the first radial coefficient {@code k1}.
     *
     * @param k1 value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK1(final double k1) {
        setParameter(K1_INDEX, k1);
    }

    /**
     * Gets the second radial coefficient {@code k2}.
     *
     * @return {@code k2}.
     */
    public double getK2() {
        return getInternalParameters()[K2_INDEX];
    }

    /**
     * Sets the second radial coefficient {@code k2}.
     *
     * @param k2 value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK2(final double k2) {
        setParameter(K2_INDEX, k2);
    }

    /**
     * Gets the third radial coefficient {@code k3}.
     *
     * @return {@code k3}.
     */
    public double getK3() {
        return getInternalParameters()[K3_INDEX];
    }

    /**
     * Sets the third radial coefficient {@code k3}.
     *
     * @param k3 value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK3(final double k3) {
        setParameter(K3_INDEX, k3);
    }

    /**
     * Gets the fourth radial coefficient {@code k4}.
     *
     * @return {@code k4}.
     */
    public double getK4() {
        return getInternalParameters()[K4_INDEX];
    }

    /**
     * Sets the fourth radial coefficient {@code k4}.
     *
     * @param k4 value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setK4(final double k4) {
        setParameter(K4_INDEX, k4);
    }

    /**
     * Gets the first tangential coefficient {@code p1}.
     *
     * @return {@code p1}.
     */
    public double getP1() {
        return getInternalParameters()[P1_INDEX];
    }

    /**
     * Sets the first tangential coefficient {@code p1}.
     *
     * @param p1 value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setP1(final double p1) {
        setParameter(P1_INDEX, p1);
    }

    /**
     * Gets the second tangential coefficient {@code p2}.
     *
     * @return {@code p2}.
     */
    public double getP2() {
        return getInternalParameters()[P2_INDEX];
    }

    /**
     * Sets the second tangential coefficient {@code p2}.
     *
     * @param p2 value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setP2(final double p2) {
        setParameter(P2_INDEX, p2);
    }

    /**
     * Gets the thin prism coefficient of the x coordinate {@code sx1}.
     *
     * @return {@code sx1}.
     */
    public double getSx1() {
        return getInternalParameters()[SX1_INDEX];
    }

    /**
     * Sets the thin prism coefficient of the x coordinate {@code sx1}.
     *
     * @param sx1 value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setSx1(final double sx1) {
        setParameter(SX1_INDEX, sx1);
    }

    /**
     * Gets the thin prism coefficient of the y coordinate {@code sy1}.
     *
     * @return {@code sy1}.
     */
    public double getSy1() {
        return getInternalParameters()[SY1_INDEX];
    }

    /**
     * Sets the thin prism coefficient of the y coordinate {@code sy1}.
     *
     * @param sy1 value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    public void setSy1(final double sy1) {
        setParameter(SY1_INDEX, sy1);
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
     * Distorts a point in normalised coordinates.
     *
     * @param x      x coordinate of the undistorted point.
     * @param y      y coordinate of the undistorted point.
     * @param result array of at least 2 elements where the distorted coordinates are stored.
     * @throws DistortionException if the radius of the point is not finite.
     */
    @Override
    protected void distort(final double x, final double y, final double[] result) throws DistortionException {
        // Math.hypot is not used because it is slower in this hot path.
        final var r = Math.sqrt(x * x + y * y);
        if (!Double.isFinite(r)) {
            throw new DistortionException(NON_FINITE_RESULT);
        }
        if (r == 0.0) {
            result[0] = 0.0;
            result[1] = 0.0;
            return;
        }
        final var scale = Math.atan(r) / r;
        evaluate(getInternalParameters(), x * scale, y * scale, result);
    }

    /**
     * Un-distorts a point in normalised coordinates, by solving the fisheye plane with a Newton solver.
     *
     * @param x         x coordinate of the distorted point.
     * @param y         y coordinate of the distorted point.
     * @param maxIters  maximum number of iterations.
     * @param tolerance tolerance of the residual.
     * @param result    array of at least 2 elements where the undistorted coordinates are stored.
     * @throws DistortionException if there is no convergence, the point is beyond the fold of the model or the
     *                             angle {@code t} of the solution is not below {@code pi/2}.
     */
    @Override
    protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                             final double[] result) throws DistortionException {
        final var params = getInternalParameters();
        final var plane = new double[2];
        DistortionNewtonSolver.solve((u, v, values) -> evaluateWithJacobian(params, u, v, values), x, y, maxIters,
                tolerance, plane);

        final var t = Math.sqrt(plane[0] * plane[0] + plane[1] * plane[1]);
        if (t >= Math.PI / 2.0) {
            throw new DistortionException("Point is outside of the field of view");
        }
        final var scale = t == 0.0 ? 1.0 : Math.tan(t) / t;
        result[0] = plane[0] * scale;
        result[1] = plane[1] * scale;
    }

    /**
     * Sets a single parameter.
     *
     * @param index index of the parameter.
     * @param value value to be set.
     * @throws IllegalArgumentException if the value is not finite.
     */
    private void setParameter(final int index, final double value) {
        final var params = getParameters();
        params[index] = value;
        setParameters(params);
    }

    /**
     * Applies the distortion to a point of the fisheye plane.
     *
     * @param params parameters of this distortion.
     * @param u      u coordinate.
     * @param v      v coordinate.
     * @param result array of at least 2 elements where the distorted coordinates are stored.
     */
    private static void evaluate(final double[] params, final double u, final double v, final double[] result) {
        final var k1 = params[K1_INDEX];
        final var k2 = params[K2_INDEX];
        final var p1 = params[P1_INDEX];
        final var p2 = params[P2_INDEX];
        final var k3 = params[K3_INDEX];
        final var k4 = params[K4_INDEX];
        final var t2 = u * u + v * v;
        final var f = 1.0 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4)));
        result[0] = u * f + 2.0 * p1 * u * v + p2 * (t2 + 2.0 * u * u) + params[SX1_INDEX] * t2;
        result[1] = v * f + p1 * (t2 + 2.0 * v * v) + 2.0 * p2 * u * v + params[SY1_INDEX] * t2;
    }

    /**
     * Applies the distortion to a point of the fisheye plane and computes its Jacobian.
     *
     * @param params parameters of this distortion.
     * @param u      u coordinate.
     * @param v      v coordinate.
     * @param result array of at least 6 elements where {@code {xd, yd, dxd/du, dxd/dv, dyd/du, dyd/dv}} is stored.
     */
    private static void evaluateWithJacobian(final double[] params, final double u, final double v,
                                             final double[] result) {
        final var k1 = params[K1_INDEX];
        final var k2 = params[K2_INDEX];
        final var p1 = params[P1_INDEX];
        final var p2 = params[P2_INDEX];
        final var k3 = params[K3_INDEX];
        final var k4 = params[K4_INDEX];
        final var sx1 = params[SX1_INDEX];
        final var sy1 = params[SY1_INDEX];
        final var t2 = u * u + v * v;
        final var f = 1.0 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4)));
        // derivative of f with respect to t^2
        final var df = k1 + t2 * (2.0 * k2 + t2 * (3.0 * k3 + t2 * 4.0 * k4));

        evaluate(params, u, v, result);
        result[2] = f + 2.0 * u * u * df + 2.0 * p1 * v + 6.0 * p2 * u + 2.0 * sx1 * u;
        result[3] = 2.0 * u * v * df + 2.0 * p1 * u + 2.0 * p2 * v + 2.0 * sx1 * v;
        result[4] = 2.0 * u * v * df + 2.0 * p1 * u + 2.0 * p2 * v + 2.0 * sy1 * u;
        result[5] = f + 2.0 * v * v * df + 6.0 * p1 * v + 2.0 * p2 * u + 2.0 * sy1 * v;
    }
}
