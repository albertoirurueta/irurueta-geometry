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

import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;

/**
 * Distortion that inverts the direction of another distortion: distorting a point with this instance
 * un-distorts it with the wrapped distortion, and un-distorting a point with this instance distorts it with the
 * wrapped distortion.
 * <p>
 * This is useful for tools that store a distortion parameter that is applied to the distorted point to obtain the
 * undistorted one. For instance, NVM files (Visual SfM) use {@code x_u = x_d (1 + k r_d^2)}, where
 * {@code r_d^2 = x_d^2 + y_d^2}. This is the inverse of a radial distortion whose distorting direction is closed
 * form, hence it can be modelled as
 * {@code new InverseDistortion(new BrownConradyDistortion(k, 0.0, 0.0, 0.0, 0.0))}: un-distorting is closed
 * form, while distorting is iterative.
 * <p>
 * The closed form flags and the ability to distort or un-distort are swapped respect to the wrapped
 * distortion. Parameters are delegated to the wrapped distortion, and {@link #getKind()} returns the kind of the
 * <b>wrapped</b> distortion, so the direction of the distortion is not part of the kind and must be stored
 * separately by callers that need to persist and re-create this instance.
 * <p>
 * This class has no copy constructor on purpose: {@code new InverseDistortion(inverseDistortion)} already exists
 * (through the constructor taking a {@link Distortion}) and wraps its argument, so that the result inverts twice.
 * Adding a constructor taking an {@code InverseDistortion} would silently change that behavior. Use
 * {@link #copy()} to obtain a deep copy: it wraps a deep copy of the wrapped distortion.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/lens-distortion.html">Lens Distortion</a>.
 */
public class InverseDistortion extends Distortion {

    /**
     * Serialization version. It is the value that was computed for the class before it declared one, so that
     * previously serialized instances can still be read.
     */
    private static final long serialVersionUID = -2090752702515849555L;

    /**
     * Wrapped distortion whose direction is inverted.
     */
    private Distortion distortion;

    /**
     * Constructor.
     *
     * @param distortion distortion to be inverted.
     * @throws IllegalArgumentException if provided distortion is null.
     */
    public InverseDistortion(final Distortion distortion) {
        if (distortion == null) {
            throw new IllegalArgumentException("distortion must not be null");
        }
        this.distortion = distortion;
    }

    /**
     * Creates a deep copy of this instance, which wraps a deep copy of the wrapped distortion.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public InverseDistortion copy() {
        return new InverseDistortion(distortion.copy());
    }

    /**
     * Replaces the whole state of this instance with the state of provided instance: this instance will wrap a
     * deep copy of the distortion wrapped by provided instance.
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
        distortion = ((InverseDistortion) other).distortion.copy();
    }

    /**
     * Gets the wrapped distortion, whose direction is inverted by this instance.
     *
     * @return wrapped distortion.
     */
    public Distortion getDistortion() {
        return distortion;
    }

    /**
     * Distorts provided 2D point and stores result into provided distorted point, by un-distorting it with the
     * wrapped distortion.
     *
     * @param undistortedPoint undistorted point to be distorted.
     * @param distortedPoint   distorted point where result is stored.
     * @throws NotSupportedException raised if the wrapped distortion does not support un-distorting points.
     * @throws DistortionException   raised if computation failed.
     */
    @Override
    public void distort(final Point2D undistortedPoint, final Point2D distortedPoint)
            throws NotSupportedException, DistortionException {
        distortion.undistort(undistortedPoint, distortedPoint);
    }

    /**
     * Un-distorts provided 2D point and stores result into provided undistorted point, by distorting it with the
     * wrapped distortion.
     *
     * @param distortedPoint   distorted point to be undistorted.
     * @param undistortedPoint undistorted point where result is stored.
     * @throws NotSupportedException raised if the wrapped distortion does not support distorting points.
     * @throws DistortionException   raised if computation failed.
     */
    @Override
    public void undistort(final Point2D distortedPoint, final Point2D undistortedPoint)
            throws NotSupportedException, DistortionException {
        distortion.distort(distortedPoint, undistortedPoint);
    }

    /**
     * Indicates whether this instance can distort points, which happens when the wrapped distortion can
     * un-distort them.
     *
     * @return true if points can be distorted, false otherwise.
     */
    @Override
    public boolean canDistort() {
        return distortion.canUndistort();
    }

    /**
     * Indicates whether this instance can un-distort points, which happens when the wrapped distortion can
     * distort them.
     *
     * @return true if points can be undistorted, false otherwise.
     */
    @Override
    public boolean canUndistort() {
        return distortion.canDistort();
    }

    /**
     * Returns the kind of the <b>wrapped</b> distortion. The direction is not reflected by the kind.
     *
     * @return kind of the wrapped distortion.
     */
    @Override
    public DistortionKind getKind() {
        return distortion.getKind();
    }

    /**
     * Gets the parameters of the wrapped distortion.
     *
     * @return a new array containing the parameters; never null.
     */
    @Override
    public double[] getParameters() {
        return distortion.getParameters();
    }

    /**
     * Sets the parameters of the wrapped distortion.
     *
     * @param parameters parameters to be set.
     * @throws IllegalArgumentException if parameters is null or its length is not valid for the wrapped
     *                                  distortion.
     */
    @Override
    public void setParameters(final double[] parameters) {
        distortion.setParameters(parameters);
    }

    /**
     * Gets the number of parameters of the wrapped distortion.
     *
     * @return number of parameters.
     */
    @Override
    public int getNumberOfParameters() {
        return distortion.getNumberOfParameters();
    }

    /**
     * Copies the parameters of the wrapped distortion into a range of an array.
     *
     * @param result array where the values are stored.
     * @param offset position of the first parameter in the array.
     * @throws IllegalArgumentException if result is null or the range does not fit in it.
     */
    @Override
    public void parameters(final double[] result, final int offset) {
        distortion.parameters(result, offset);
    }

    /**
     * Sets the parameters of the wrapped distortion from a range of an array.
     *
     * @param parameters array containing the values.
     * @param offset     position of the first parameter in the array.
     * @throws IllegalArgumentException if parameters is null, the range does not fit in it or the values are not
     *                                  valid for the wrapped distortion.
     */
    @Override
    public void setParameters(final double[] parameters, final int offset) {
        distortion.setParameters(parameters, offset);
    }

    /**
     * Indicates whether {@link #distort(Point2D, Point2D)} is closed form, which happens when un-distorting
     * is closed form in the wrapped distortion.
     *
     * @return true if distorting a point has a closed form, false otherwise.
     */
    @Override
    public boolean isDistortClosedForm() {
        return distortion.isUndistortClosedForm();
    }

    /**
     * Indicates whether {@link #undistort(Point2D, Point2D)} is closed form, which happens when distorting
     * is closed form in the wrapped distortion.
     *
     * @return true if un-distorting a point has a closed form, false otherwise.
     */
    @Override
    public boolean isUndistortClosedForm() {
        return distortion.isDistortClosedForm();
    }
}
