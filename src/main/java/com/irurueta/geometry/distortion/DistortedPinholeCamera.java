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

import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

import java.io.Serializable;
import java.util.ArrayList;
import java.util.List;

/**
 * Pinhole camera followed by a lens distortion.
 * <p>
 * Points are first projected linearly with the {@link PinholeCamera} to ideal pixels, and then the
 * {@link Distortion} is applied to obtain distorted pixels. The distortion is applied in normalised coordinates:
 * pixels are converted with the intrinsic parameters of the camera as {@code y = (v - cy) / fy} and
 * {@code x = (u - cx - s * y) / fx}, the distortion is applied, and the result is converted back to pixels with
 * {@code u = fx * x + s * y + cx} and {@code v = fy * y + cy}. The intrinsic parameters are read from the
 * camera on each call, so changes made to the camera are taken into account. If they are not available (for
 * instance, for a camera built from a raw matrix), the camera is decomposed.
 * <p>
 * The distortion must be a model in normalised coordinates, such as {@link BrownConradyDistortion} or
 * {@link KannalaBrandtDistortion}, or a {@link RadialDistortion} with its default focal lengths, skew and center.
 * A {@link RadialDistortion} configured with its own focal length would apply the intrinsics twice.
 * <p>
 * Points at 90 degrees or more from the optical axis and points behind the camera are not supported by the
 * fisheye models of this package.
 * <p>
 * This class does not extend {@link com.irurueta.geometry.Camera} on purpose: after a distortion a line is not
 * a line and a conic is not a conic, so most of the contract of that class (back-projection of lines and conics,
 * projection of quadrics) cannot hold. Only the projection and back-projection of points are provided.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distorted-pinhole-camera.html">Camera with lens distortion: DistortedPinholeCamera</a>.
 */
public class DistortedPinholeCamera implements Serializable, Copyable<DistortedPinholeCamera> {

    /**
     * Serialization version.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Linear camera.
     */
    private PinholeCamera camera;

    /**
     * Lens distortion, in normalised coordinates.
     */
    private Distortion distortion;

    /**
     * Constructor.
     *
     * @param camera     linear camera.
     * @param distortion lens distortion in normalised coordinates.
     * @throws IllegalArgumentException if any argument is null.
     */
    public DistortedPinholeCamera(final PinholeCamera camera, final Distortion distortion) {
        if (camera == null || distortion == null) {
            throw new IllegalArgumentException("camera and distortion must not be null");
        }
        this.camera = camera;
        this.distortion = distortion;
    }

    /**
     * Copy constructor. Creates a deep copy of provided instance: the camera and the distortion are copied too,
     * so no state is shared with the source.
     *
     * @param other instance to copy from.
     * @throws NullPointerException if provided instance is null.
     */
    public DistortedPinholeCamera(final DistortedPinholeCamera other) {
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance with the same state.
     */
    @Override
    public DistortedPinholeCamera copy() {
        return new DistortedPinholeCamera(this);
    }

    /**
     * Replaces the whole state of this instance with a deep copy of the state of provided instance. The camera
     * and distortion are replaced by new copies, not overwritten.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if provided instance is null.
     * @throws IllegalArgumentException if provided instance is not of the same concrete class as this instance
     *                                  (this instance is left unmodified).
     */
    @Override
    public void copyFrom(final DistortedPinholeCamera other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        // build all copies first, so that this instance is not modified if any of them fails
        final var cameraCopy = other.camera.copy();
        final var distortionCopy = other.distortion.copy();
        camera = cameraCopy;
        distortion = distortionCopy;
    }

    /**
     * Copies the state of this instance into provided instance. Equivalent to {@code result.copyFrom(this)}.
     *
     * @param result instance where the copy is stored.
     * @throws NullPointerException     if provided instance is null.
     * @throws IllegalArgumentException if provided instance is not of the same concrete class as this instance
     *                                  (provided instance is left unmodified).
     */
    @Override
    public void copyTo(final DistortedPinholeCamera result) {
        result.copyFrom(this);
    }

    /**
     * Gets the linear camera.
     *
     * @return linear camera.
     */
    public PinholeCamera getCamera() {
        return camera;
    }

    /**
     * Sets the linear camera.
     *
     * @param camera linear camera.
     * @throws IllegalArgumentException if camera is null.
     */
    public void setCamera(final PinholeCamera camera) {
        if (camera == null) {
            throw new IllegalArgumentException("camera must not be null");
        }
        this.camera = camera;
    }

    /**
     * Gets the lens distortion.
     *
     * @return lens distortion.
     */
    public Distortion getDistortion() {
        return distortion;
    }

    /**
     * Sets the lens distortion.
     *
     * @param distortion lens distortion in normalised coordinates.
     * @throws IllegalArgumentException if distortion is null.
     */
    public void setDistortion(final Distortion distortion) {
        if (distortion == null) {
            throw new IllegalArgumentException("distortion must not be null");
        }
        this.distortion = distortion;
    }

    /**
     * Projects a 3D point into a distorted pixel.
     *
     * @param point 3D point to be projected.
     * @return distorted pixel.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot distort points.
     * @throws DistortionException   if distortion computation failed.
     */
    public Point2D project(final Point3D point) throws CameraException, NotSupportedException, DistortionException {
        final var result = Point2D.create();
        project(point, result);
        return result;
    }

    /**
     * Projects a 3D point into a distorted pixel and stores it into provided instance.
     *
     * @param point  3D point to be projected.
     * @param result instance where the distorted pixel is stored.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot distort points.
     * @throws DistortionException   if distortion computation failed.
     */
    public void project(final Point3D point, final Point2D result)
            throws CameraException, NotSupportedException, DistortionException {
        final var ideal = Point2D.create();
        camera.project(point, ideal);
        distort(ideal, result);
    }

    /**
     * Projects 3D points into distorted pixels.
     *
     * @param points 3D points to be projected.
     * @return distorted pixels.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot distort points.
     * @throws DistortionException   if distortion computation failed.
     */
    public List<Point2D> project(final List<Point3D> points)
            throws CameraException, NotSupportedException, DistortionException {
        final var size = points.size();
        final var result = new ArrayList<Point2D>(size);
        for (var i = 0; i < size; i++) {
            result.add(Point2D.create());
        }
        project(points, result);
        return result;
    }

    /**
     * Projects 3D points into distorted pixels and stores them into provided list.
     *
     * @param points 3D points to be projected.
     * @param result list where distorted pixels are stored.
     * @throws IllegalArgumentException if both lists don't have the same size.
     * @throws CameraException          if the camera cannot be decomposed.
     * @throws NotSupportedException    if the distortion cannot distort points.
     * @throws DistortionException      if distortion computation failed.
     */
    public void project(final List<Point3D> points, final List<Point2D> result)
            throws CameraException, NotSupportedException, DistortionException {
        if (points.size() != result.size()) {
            throw new IllegalArgumentException();
        }
        final var size = points.size();
        for (var i = 0; i < size; i++) {
            project(points.get(i), result.get(i));
        }
    }

    /**
     * Back-projects a distorted pixel into a 3D point of its ray of light.
     * The solution is not unique: any point of the ray is valid.
     *
     * @param pixel distorted pixel.
     * @return a 3D point of the ray.
     * @throws CameraException       if the camera is degenerate or cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot un-distort points.
     * @throws DistortionException   if un-distortion computation failed.
     */
    public Point3D backProject(final Point2D pixel)
            throws CameraException, NotSupportedException, DistortionException {
        final var result = Point3D.create();
        backProject(pixel, result);
        return result;
    }

    /**
     * Back-projects a distorted pixel into a 3D point of its ray of light and stores it into provided instance.
     *
     * @param pixel  distorted pixel.
     * @param result instance where the 3D point is stored.
     * @throws CameraException       if the camera is degenerate or cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot un-distort points.
     * @throws DistortionException   if un-distortion computation failed.
     */
    public void backProject(final Point2D pixel, final Point3D result)
            throws CameraException, NotSupportedException, DistortionException {
        final var ideal = Point2D.create();
        undistort(pixel, ideal);
        camera.backProject(ideal, result);
    }

    /**
     * Converts an ideal pixel into a distorted pixel.
     *
     * @param idealPixel ideal pixel.
     * @return distorted pixel.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot distort points.
     * @throws DistortionException   if distortion computation failed.
     */
    public Point2D distort(final Point2D idealPixel)
            throws CameraException, NotSupportedException, DistortionException {
        final var result = Point2D.create();
        distort(idealPixel, result);
        return result;
    }

    /**
     * Converts an ideal pixel into a distorted pixel and stores it into provided instance.
     *
     * @param idealPixel     ideal pixel.
     * @param distortedPixel instance where the distorted pixel is stored. It can be the same as idealPixel.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot distort points.
     * @throws DistortionException   if distortion computation failed.
     */
    public void distort(final Point2D idealPixel, final Point2D distortedPixel)
            throws CameraException, NotSupportedException, DistortionException {
        convert(idealPixel, distortedPixel, true);
    }

    /**
     * Converts a distorted pixel into an ideal pixel.
     *
     * @param distortedPixel distorted pixel.
     * @return ideal pixel.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot un-distort points.
     * @throws DistortionException   if un-distortion computation failed.
     */
    public Point2D undistort(final Point2D distortedPixel)
            throws CameraException, NotSupportedException, DistortionException {
        final var result = Point2D.create();
        undistort(distortedPixel, result);
        return result;
    }

    /**
     * Converts a distorted pixel into an ideal pixel and stores it into provided instance.
     *
     * @param distortedPixel distorted pixel.
     * @param idealPixel     instance where the ideal pixel is stored. It can be the same as distortedPixel.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotSupportedException if the distortion cannot un-distort points.
     * @throws DistortionException   if un-distortion computation failed.
     */
    public void undistort(final Point2D distortedPixel, final Point2D idealPixel)
            throws CameraException, NotSupportedException, DistortionException {
        convert(distortedPixel, idealPixel, false);
    }

    /**
     * Converts a pixel to normalised coordinates, applies the distortion or its inverse, and converts back to
     * pixels.
     *
     * @param input    input pixel.
     * @param output   instance where the output pixel is stored.
     * @param distort  true to distort, false to un-distort.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotSupportedException if the distortion does not support the operation.
     * @throws DistortionException   if the computation failed.
     */
    private void convert(final Point2D input, final Point2D output, final boolean distort)
            throws CameraException, NotSupportedException, DistortionException {
        try {
            if (!camera.areIntrinsicParametersAvailable()) {
                camera.decompose(true, false);
            }
            final var intrinsics = camera.getIntrinsicParameters();
            final var fx = intrinsics.getHorizontalFocalLength();
            final var fy = intrinsics.getVerticalFocalLength();
            final var cx = intrinsics.getHorizontalPrincipalPoint();
            final var cy = intrinsics.getVerticalPrincipalPoint();
            final var skew = intrinsics.getSkewness();

            final var y = (input.getInhomY() - cy) / fy;
            final var x = (input.getInhomX() - cx - skew * y) / fx;

            final var normalizedInput = new InhomogeneousPoint2D(x, y);
            final var normalizedOutput = new InhomogeneousPoint2D();
            if (distort) {
                distortion.distort(normalizedInput, normalizedOutput);
            } else {
                distortion.undistort(normalizedInput, normalizedOutput);
            }

            final var xo = normalizedOutput.getInhomX();
            final var yo = normalizedOutput.getInhomY();
            output.setInhomogeneousCoordinates(fx * xo + skew * yo + cx, fy * yo + cy);
        } catch (final NotAvailableException e) {
            throw new CameraException(e);
        }
    }
}
