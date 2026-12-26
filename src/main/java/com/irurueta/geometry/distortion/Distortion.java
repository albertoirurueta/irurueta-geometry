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

import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;

import java.io.Serializable;
import java.util.ArrayList;
import java.util.List;

/**
 * This class accounts for any possible distortion that might occur on 2D
 * points. This might occur for instance when using cameras that produce
 * additional distortion (such as radial distortion) not modelled in the general
 * camera model.
 * This class is abstract, specific implementations for each kind of supported
 * distortion exists.
 * <p>
 * If a coordinate of a point to be distorted or un-distorted is not finite, or a coordinate of the result is not
 * finite (e.g. because of an overflow), a {@link DistortionException} is raised and the output point is not modified.
 * <p>
 * Distortions are {@link Copyable}: copies are deep and only instances of the same concrete class can be copied into
 * each other.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/lens-distortion.html">Lens Distortion</a>.
 */
public abstract class Distortion implements Serializable, Copyable<Distortion> {

    /**
     * Serialization version. It is the value that was computed for the class before it declared one, so that
     * previously serialized instances can still be read.
     */
    private static final long serialVersionUID = 6564731538586836869L;

    /**
     * Constructor.
     */
    protected Distortion() {
    }

    /**
     * Creates a distortion of the given kind from an array of parameters, in the order documented by the kind.
     * The provided array is copied, so later changes to it do not affect the returned instance.
     *
     * @param kind       kind of distortion to be created.
     * @param parameters parameters of the distortion.
     * @return a new distortion.
     * @throws IllegalArgumentException if kind or parameters are null, or the length of the parameters is not
     *                                  valid for the kind.
     */
    public static Distortion create(final DistortionKind kind, final double[] parameters) {
        if (kind == null || parameters == null) {
            throw new IllegalArgumentException("kind and parameters must not be null");
        }
        final var numParameters = kind.getNumParameters();
        if (numParameters != DistortionKind.VARIABLE_NUM_PARAMETERS && parameters.length != numParameters) {
            throw new IllegalArgumentException("wrong number of parameters for " + kind);
        }

        final var copy = parameters.clone();
        return switch (kind) {
            case BROWN_RADIAL_DISTORTION -> new RadialDistortion(copy);
            case BROWN_CONRADY_DISTORTION -> new BrownConradyDistortion(copy);
            case RATIONAL_DISTORTION -> new RationalDistortion(copy);
            case KANNALA_BRANDT_DISTORTION -> new KannalaBrandtDistortion(copy);
            case FIELD_OF_VIEW_DISTORTION -> new FieldOfViewDistortion(copy);
            case THIN_PRISM_FISHEYE_DISTORTION -> new ThinPrismFisheyeDistortion(copy);
            case DIVISION_DISTORTION -> new DivisionDistortion(copy);
        };
    }

    /**
     * Copies the state of this instance into provided instance.
     *
     * @param result instance where the copy is stored.
     * @throws NullPointerException     if provided instance is {@code null}.
     * @throws IllegalArgumentException if provided instance is not of the same concrete class as this instance
     *                                  (provided instance is left unmodified).
     */
    @Override
    public void copyTo(final Distortion result) {
        result.copyFrom(this);
    }

    /**
     * Distorts provided 2D point.
     *
     * @param undistortedPoint undistorted point to be distorted.
     * @return distorted point.
     * @throws NotSupportedException raised if distortion implementation does
     *                               not support distorting points.
     * @throws DistortionException   raised if distortion computation failed.
     */
    public Point2D distort(final Point2D undistortedPoint) throws NotSupportedException, DistortionException {
        final var distortedPoint = Point2D.create();
        distort(undistortedPoint, distortedPoint);
        return distortedPoint;
    }

    /**
     * Distorts provided 2D points.
     *
     * @param undistortedPoints list of undistorted points to be distorted.
     * @return distorted points.
     * @throws NotSupportedException raised if distortion implementation does
     *                               not support distorting points.
     * @throws DistortionException   raised if distortion computation failed.
     */
    public List<Point2D> distort(final List<Point2D> undistortedPoints) throws NotSupportedException,
            DistortionException {
        final var size = undistortedPoints.size();
        final var distortedPoints = new ArrayList<Point2D>(size);
        for (var i = 0; i < size; i++) {
            distortedPoints.add(Point2D.create());
        }
        distort(undistortedPoints, distortedPoints);
        return distortedPoints;
    }

    /**
     * Distorts provided 2D points and stores them into provided distorted
     * points list.
     *
     * @param undistortedPoints list of undistorted points to be distorted.
     * @param distortedPoints   distorted points where result is stored.
     * @throws IllegalArgumentException if both lists don't have the same size.
     * @throws NotSupportedException    raised if distortion implementation does
     *                                  not support distorting points.
     * @throws DistortionException      raised if distortion computation failed.
     */
    public void distort(final List<Point2D> undistortedPoints, final List<Point2D> distortedPoints)
            throws NotSupportedException, DistortionException {
        if (undistortedPoints.size() != distortedPoints.size()) {
            throw new IllegalArgumentException();
        }

        final var it1 = undistortedPoints.iterator();
        final var it2 = distortedPoints.iterator();
        while (it1.hasNext() && it2.hasNext()) {
            final var undistortedPoint = it1.next();
            final var distortedPoint = it2.next();
            distort(undistortedPoint, distortedPoint);
        }
    }

    /**
     * Un-distorts provided 2D point.
     *
     * @param distortedPoint distorted point to be undistorted
     * @return undistorted point.
     * @throws NotSupportedException raised if distortion implementation does
     *                               not support un-distorting points.
     * @throws DistortionException   raised if un-distortion computation failed.
     */
    public Point2D undistort(final Point2D distortedPoint) throws NotSupportedException, DistortionException {
        final var undistortedPoint = Point2D.create();
        undistort(distortedPoint, undistortedPoint);
        return undistortedPoint;
    }

    /**
     * Un-distorts provided 2D points.
     *
     * @param distortedPoints list of distorted points to be undistorted
     * @return undistorted points.
     * @throws NotSupportedException raised if distortion implementation does
     *                               not support un-distorting points.
     * @throws DistortionException   raised if un-distortion computation failed.
     */
    public List<Point2D> undistort(final List<Point2D> distortedPoints) throws NotSupportedException,
            DistortionException {
        final var size = distortedPoints.size();
        final var undistortedPoints = new ArrayList<Point2D>(size);
        for (var i = 0; i < size; i++) {
            undistortedPoints.add(Point2D.create());
        }
        undistort(distortedPoints, undistortedPoints);
        return undistortedPoints;
    }

    /**
     * Un-distorts provided 2D points and stores them into provided undistorted
     * points list.
     *
     * @param distortedPoints   list of distorted points to be undistorted.
     * @param undistortedPoints undistorted points where result is stored.
     * @throws IllegalArgumentException if both lists don't have the same size.
     * @throws NotSupportedException    raised if distortion implementation does
     *                                  not support un-distorting points.
     * @throws DistortionException      raised if un-distortion computation failed.
     */
    public void undistort(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) throws NotSupportedException,
            DistortionException {
        if (distortedPoints.size() != undistortedPoints.size()) {
            throw new IllegalArgumentException();
        }

        final var it1 = distortedPoints.iterator();
        final var it2 = undistortedPoints.iterator();
        while (it1.hasNext() && it2.hasNext()) {
            final var distortedPoint = it1.next();
            final var undistortedPoint = it2.next();
            undistort(distortedPoint, undistortedPoint);
        }
    }

    /**
     * Distorts provided 2D point and stores result into provided distorted
     * point.
     *
     * @param undistortedPoint undistorted point to be undistorted.
     * @param distortedPoint   distorted point where result is stored.
     * @throws NotSupportedException raised if distortion implementation does
     *                               not support distorting points.
     * @throws DistortionException   raised if distortion computation failed, or if a coordinate of the point or of
     *                               the result is not finite (the distorted point is not modified).
     */
    public abstract void distort(Point2D undistortedPoint, Point2D distortedPoint)
            throws NotSupportedException, DistortionException;

    /**
     * Un-distorts provided 2D point and stores result into provided undistorted
     * point.
     *
     * @param distortedPoint   distorted point to be undistorted.
     * @param undistortedPoint undistorted point where result is stored.
     * @throws NotSupportedException raised if distortion implementation does
     *                               not support un-distorting points.
     * @throws DistortionException   raised if un-distortion computation failed, or if a coordinate of the point or
     *                               of the result is not finite (the undistorted point is not modified).
     */
    public abstract void undistort(Point2D distortedPoint, Point2D undistortedPoint)
            throws NotSupportedException, DistortionException;

    /**
     * Indicates whether this instance can distort points.
     *
     * @return true if points can be distorted, false otherwise.
     */
    public abstract boolean canDistort();

    /**
     * Indicates whether this instance can un-distort points.
     *
     * @return true if points can be undistorted, false otherwise.
     */
    public abstract boolean canUndistort();

    /**
     * Returns kind of distortion.
     *
     * @return kind of distortion.
     */
    public abstract DistortionKind getKind();

    /**
     * Gets the parameters of this distortion, in the order documented by the {@link DistortionKind} returned by
     * {@link #getKind()}.
     *
     * @return a new array containing the parameters; never null.
     */
    public abstract double[] getParameters();

    /**
     * Sets the parameters of this distortion, in the order documented by the {@link DistortionKind} returned by
     * {@link #getKind()}.
     *
     * @param parameters parameters to be set.
     * @throws IllegalArgumentException if parameters is null or its length is not valid for this distortion.
     */
    public abstract void setParameters(double[] parameters);

    /**
     * Gets the number of parameters of this distortion, which is the length of the array returned by
     * {@link #getParameters()}.
     * <p>
     * This implementation calls {@link #getParameters()}, which creates an array. The distortions of this library
     * create no objects.
     *
     * @return number of parameters.
     */
    public int getNumberOfParameters() {
        return getParameters().length;
    }

    /**
     * Copies the parameters of this distortion into a range of an array, in the order of {@link #getParameters()}.
     * <p>
     * This implementation calls {@link #getParameters()}, which creates an array. The distortions of this library
     * create no objects.
     *
     * @param result array where {@link #getNumberOfParameters()} values are stored.
     * @param offset position of the first parameter in the array.
     * @throws IllegalArgumentException if result is null or the range does not fit in it (result is not modified).
     */
    public void parameters(final double[] result, final int offset) {
        final var values = getParameters();
        checkRange(result, offset, values.length);
        System.arraycopy(values, 0, result, offset, values.length);
    }

    /**
     * Sets the parameters of this distortion from a range of an array, in the order of {@link #getParameters()}.
     * The values are copied, so later changes to the array do not affect this instance.
     * <p>
     * The values are validated as in {@link #setParameters(double[])}. This implementation copies them into a new
     * array and calls that method. {@link NormalizedDistortion} and an {@link InverseDistortion} wrapping one
     * create no objects after the first call, except for what a subclass needs to refresh its own cached values.
     *
     * @param parameters array containing {@link #getNumberOfParameters()} values.
     * @param offset     position of the first parameter in the array.
     * @throws IllegalArgumentException if parameters is null, the range does not fit in it or the values are not
     *                                  valid for this distortion (this instance is not modified).
     */
    public void setParameters(final double[] parameters, final int offset) {
        final var length = getNumberOfParameters();
        checkRange(parameters, offset, length);
        final var values = new double[length];
        System.arraycopy(parameters, offset, values, 0, length);
        setParameters(values);
    }

    /**
     * Indicates whether {@link #distort(Point2D, Point2D)} is computed with a closed form expression
     * (true) or with an iterative method (false).
     *
     * @return true if distorting a point has a closed form, false otherwise.
     */
    public abstract boolean isDistortClosedForm();

    /**
     * Indicates whether {@link #undistort(Point2D, Point2D)} is computed with a closed form expression
     * (true) or with an iterative method (false).
     *
     * @return true if un-distorting a point has a closed form, false otherwise.
     */
    public abstract boolean isUndistortClosedForm();

    /**
     * Checks that a range is contained in an array.
     *
     * @param array  array.
     * @param offset start of the range.
     * @param length number of values of the range.
     * @throws IllegalArgumentException if the array is null or the range does not fit in it.
     */
    static void checkRange(final double[] array, final int offset, final int length) {
        // array.length - length cannot overflow, unlike offset + length
        if (array == null || offset < 0 || offset > array.length - length) {
            throw new IllegalArgumentException("range does not fit in the array");
        }
    }
}
