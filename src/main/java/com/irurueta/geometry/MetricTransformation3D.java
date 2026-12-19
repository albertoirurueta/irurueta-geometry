/*
 * Copyright (C) 2012 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.MetricTransformation3DEstimator;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.PlaneCorrespondenceMetricTransformation3DEstimator;

import java.io.Serializable;
import java.util.ArrayList;
import java.util.List;

/**
 * This class performs metric transformations on 3D space.
 * Metric transformations include transformations related to rotations,
 * translations and scale.
 * <p>
 * A metric (similarity) transformation is a Euclidean transformation with an isotropic scale, preserving
 * angles and ratios of lengths, see Hartley and Zisserman, Multiple View Geometry in Computer Vision, 2nd
 * ed., Cambridge University Press, 2003, sections 3.4 to 3.7 (hierarchy of 3D transformations and its
 * invariants). The mathematical details are explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html">Transformations</a>.
 */
@SuppressWarnings("DuplicatedCode")
public class MetricTransformation3D extends EuclideanTransformation3D implements Serializable {

    /**
     * Default scale factor, which leaves objects with the same scale.
     */
    public static final double DEFAULT_SCALE = 1.0;

    /**
     * Scale factor. Negative values mean that objects get reversed. Values
     * greater than 1.0 means that objects get enlarged and values between 0.0
     * and 1.0 means that objects get reduced.
     */
    private double scale;

    /**
     * Empty constructor.
     * Creates transformation that has no effect.
     */
    public MetricTransformation3D() {
        super();
        scale = DEFAULT_SCALE;
    }

    /**
     * Creates transformation with provided rotation.
     *
     * @param rotation a 3D rotation.
     * @throws NullPointerException raised if provided rotation is null.
     */
    public MetricTransformation3D(final Rotation3D rotation) {
        super(rotation);
        scale = DEFAULT_SCALE;
    }

    /**
     * Creates transformation with provided 3D translation.
     *
     * @param translation array indicating 3D translation using inhomogeneous
     *                    coordinates.
     * @throws NullPointerException     raised if provided array is null.
     * @throws IllegalArgumentException raised if length of array is not equal
     *                                  to NUM_TRANSLATION_COORDS.
     */
    public MetricTransformation3D(final double[] translation) {
        super(translation);
        scale = DEFAULT_SCALE;
    }

    /**
     * Creates transformation with provided scale value.
     *
     * @param scale Scale value. Values between 0.0 and 1.0 reduce objects,
     *              values greater than 1.0 enlarge objects and negative values reverse
     *              objects.
     */
    public MetricTransformation3D(final double scale) {
        super();
        this.scale = scale;
    }

    /**
     * Creates transformation with provided rotation, translation and scale
     * value.
     *
     * @param rotation    a 3D rotation.
     * @param translation array indicating 3D translation using inhomogeneous
     *                    coordinates.
     * @param scale       scale value. Values between 0.0 and 1.0 reduce objects,
     *                    values greater than 1.0 enlarge objects and negative values reverse
     *                    objects.
     * @throws NullPointerException     raised if provided array is null or if
     *                                  rotation is null.
     * @throws IllegalArgumentException raised if length of array is not equal
     *                                  to NUM_TRANSLATION_COORDS.
     */
    public MetricTransformation3D(final Rotation3D rotation, final double[] translation, final double scale) {
        super(rotation, translation);
        this.scale = scale;
    }

    /**
     * Creates transformation by estimating its internal values using provided 4
     * corresponding original and transformed points.
     *
     * @param inputPoint1  1st input point.
     * @param inputPoint2  2nd input point.
     * @param inputPoint3  3rd input point.
     * @param inputPoint4  4th input point.
     * @param outputPoint1 1st transformed point corresponding to 1st input
     *                     point.
     * @param outputPoint2 2nd transformed point corresponding to 2nd input
     *                     point.
     * @param outputPoint3 3rd transformed point corresponding to 3rd input
     *                     point.
     * @param outputPoint4 4th transformed point corresponding to 4th input
     *                     point.
     * @throws CoincidentPointsException raised if transformation cannot be
     *                                   estimated for some reason (point configuration degeneracy, duplicate
     *                                   points or numerical instabilities).
     */
    public MetricTransformation3D(
            final Point3D inputPoint1, final Point3D inputPoint2, final Point3D inputPoint3, final Point3D inputPoint4,
            final Point3D outputPoint1, final Point3D outputPoint2, final Point3D outputPoint3,
            final Point3D outputPoint4) throws CoincidentPointsException {
        internalSetMetricTransformationFromPoints(inputPoint1, inputPoint2, inputPoint3, inputPoint4, outputPoint1,
                outputPoint2, outputPoint3, outputPoint4);
    }

    /**
     * Creates transformation by estimating its internal values using provided 4
     * corresponding original and transformed planes.
     * A minimum of 4 planes is required: three planes always meet at a single
     * point (or along a line), so the scale of the transformation cannot be
     * observed from them.
     * Planes are degenerate when their normals do not span the whole 3D space
     * (e.g. all of them parallel to the same direction) or when all of them pass
     * through the same point.
     * The sign of each output plane is irrelevant (planes are homogeneous), and
     * provided planes are not modified.
     *
     * @param inputPlane1  1st input plane.
     * @param inputPlane2  2nd input plane.
     * @param inputPlane3  3rd input plane.
     * @param inputPlane4  4th input plane.
     * @param outputPlane1 1st transformed plane corresponding to 1st input
     *                     plane.
     * @param outputPlane2 2nd transformed plane corresponding to 2nd input
     *                     plane.
     * @param outputPlane3 3rd transformed plane corresponding to 3rd input
     *                     plane.
     * @param outputPlane4 4th transformed plane corresponding to 4th input
     *                     plane.
     * @throws CoincidentPlanesException raised if transformation cannot be
     *                                   estimated for some reason (plane configuration degeneracy such as
     *                                   normals not spanning 3D space or all planes passing through the same
     *                                   point, or numerical instabilities).
     */
    public MetricTransformation3D(
            final Plane inputPlane1, final Plane inputPlane2, final Plane inputPlane3, final Plane inputPlane4,
            final Plane outputPlane1, final Plane outputPlane2, final Plane outputPlane3,
            final Plane outputPlane4) throws CoincidentPlanesException {
        internalSetMetricTransformationFromPlanes(inputPlane1, inputPlane2, inputPlane3, inputPlane4, outputPlane1,
                outputPlane2, outputPlane3, outputPlane4);
    }

    /**
     * Copy constructor. Makes an independent deep copy of provided transformation.
     *
     * @param other transformation to copy from.
     * @throws NullPointerException if provided transformation is {@code null}.
     */
    public MetricTransformation3D(final MetricTransformation3D other) {
        super();
        copyFrom(other);
    }

    /**
     * Creates a deep copy of this transformation.
     *
     * @return a new transformation of the same class with the same state.
     */
    @Override
    public MetricTransformation3D copy() {
        return new MetricTransformation3D(this);
    }

    /**
     * Replaces the state of this transformation with a deep copy of the state of provided transformation.
     *
     * @param other transformation to copy from.
     * @throws NullPointerException     if provided transformation is {@code null}.
     * @throws IllegalArgumentException if provided transformation is not of the same concrete class as this
     *                                  transformation (this transformation is left unmodified).
     */
    @Override
    public void copyFrom(final Transformation3D other) {
        super.copyFrom(other);
        scale = ((MetricTransformation3D) other).scale;
    }

    /**
     * Returns scale of this transformation.
     * A value between 0.0 and 1.0 indicates that objects will be reduced,
     * a value greater than 1.0 indicates that objects will be enlarged, and a
     * negative value indicates that objects will be reversed.
     *
     * @return scale.
     */
    public double getScale() {
        return scale;
    }

    /**
     * Sets scale of this transformation.
     *
     * @param scale Scale value to be set. A value between 0.0 and 1.0 indicates
     *              that objects will be reduced, a value greater than 1.0 indicates that
     *              objects will be enlarged, and a negative value indicates that objects
     *              will be reversed.
     */
    public void setScale(final double scale) {
        this.scale = scale;
    }

    /**
     * Represents this transformation as a 4x4 matrix and stores the result in
     * provided instance.
     *
     * @param m instance where transformation matrix will be stored.
     * @throws IllegalArgumentException Raised if provided instance is not a 4x4
     *                                  matrix.
     */
    @Override
    public void asMatrix(final Matrix m) {
        if (m.getRows() != HOM_COORDS || m.getColumns() != HOM_COORDS) {
            throw new IllegalArgumentException();
        }

        // set rotation
        final var rot = getRotation().asInhomogeneousMatrix();
        rot.multiplyByScalar(scale);

        m.setSubmatrix(0, 0, Rotation3D.INHOM_COORDS - 1,
                Rotation3D.INHOM_COORDS - 1, rot);

        final var translation = getTranslation();

        // set translation
        m.setSubmatrix(0, HOM_COORDS - 1, translation.length - 1,
                HOM_COORDS - 1, translation);

        // set last element
        m.setElementAt(HOM_COORDS - 1, HOM_COORDS - 1, 1.0);
    }

    /**
     * Transforms input point using this transformation and stores the result in
     * provided output points.
     *
     * @param inputPoint  point to be transformed.
     * @param outputPoint instance where transformed point data will be stored.
     */
    @Override
    public void transform(final Point3D inputPoint, final Point3D outputPoint) {
        inputPoint.normalize();
        getRotation().rotate(inputPoint, outputPoint);

        final var translation = getTranslation();

        outputPoint.setInhomogeneousCoordinates(scale * outputPoint.getInhomX() + translation[0],
                scale * outputPoint.getInhomY() + translation[1],
                scale * outputPoint.getInhomZ() + translation[2]);
    }

    /**
     * Inverses this transformation.
     */
    @Override
    public void inverse() {
        inverse(this);
    }

    /**
     * Computes the inverse of this transformation and returns the result as a
     * new transformation instance.
     *
     * @return inverse transformation.
     */
    @Override
    public Transformation3D inverseAndReturnNew() {
        final var result = new MetricTransformation3D();
        inverse(result);
        return result;
    }

    /**
     * Converts this transformation into a metric transformation.
     * Because this method is inherited, and this instance is already metric,
     * this method just returns a copy of this transformation.
     *
     * @return this transformation converted into a metric transformation.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    @Override
    public MetricTransformation3D toMetric() {
        return new MetricTransformation3D(getRotation(), getTranslation(), scale);
    }

    /**
     * Converts this transformation into an affine transformation.
     *
     * @return this transformation converted into an affine transformation.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    @Override
    public AffineTransformation3D toAffine() {
        return new AffineTransformation3D(scale, getRotation(), getTranslation());
    }

    /**
     * Converts this transformation into a metric transformation and stores the result in provided instance.
     * Because this method is inherited, and this instance is already metric, this method actually copies this
     * instance into provided result: the result contains independent copies of the rotation and translation of
     * this transformation, and the same scale.
     *
     * @param result instance where the metric transformation will be stored.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    @Override
    public void toMetric(final MetricTransformation3D result) {
        super.toMetric(result);
        result.setScale(scale);
    }

    /**
     * Converts this transformation into an affine transformation and stores the result in provided instance.
     * The linear part of the result is the rotation multiplied by the scale. The result contains independent copies
     * of the data of this transformation.
     *
     * @param result instance where the affine transformation will be stored.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    @Override
    public void toAffine(final AffineTransformation3D result) {
        final var a = getRotation().asInhomogeneousMatrix();
        a.multiplyByScalar(scale);
        result.setA(a);
        result.setTranslation(getTranslation().clone());
    }

    /**
     * Converts this transformation into a projective transformation and stores the result in provided instance.
     * The matrix of the result takes the scale of this transformation into account.
     *
     * @param result instance where the projective transformation will be stored.
     */
    @Override
    public void toProjective(final ProjectiveTransformation3D result) {
        result.setT(asMatrix());
        result.normalize();
    }

    /**
     * Sets the scale, rotation and translation of this transformation from provided 4x4 homogeneous matrix.
     * The matrix is normalized by its last element, and must have affine form (last row equal to
     * [0 0 0 1]) and its upper-left 3x3 block A must satisfy A * A' = s^2 * I. The scale is
     * recovered from A and the rotation is the closest orthonormal matrix to A / s.
     * See the documentation page Transformations for details.
     *
     * @param m         homogeneous transformation matrix.
     * @param threshold relative threshold used to check the matrix.
     * @throws InvalidTransformationMatrixException if the matrix is not a valid metric transformation matrix.
     * @throws IllegalArgumentException             if threshold is negative.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    @Override
    public void fromMatrix(final Matrix m, final double threshold) throws InvalidTransformationMatrixException {
        final var a = validLinearPart(m, threshold);
        if (a == null) {
            throw new InvalidTransformationMatrixException();
        }

        try {
            final var newScale = TransformationMatrixHelper.similarityScale(a, 3, threshold);
            final var r = TransformationMatrixHelper.closestRotation(a, newScale);
            // a new rotation is created (keeping the rotation type) because the current one may be shared
            final var newRotation = Rotation3D.create(getRotation().getType());
            newRotation.fromInhomogeneousMatrix(r, Rotation3D.DEFAULT_VALID_THRESHOLD);
            setRotation(newRotation);
            final var w = m.getElementAt(3, 3);
            final var newTranslation = new double[]{
                m.getElementAt(0, 3) / w, m.getElementAt(1, 3) / w, m.getElementAt(2, 3) / w};
            setTranslation(newTranslation);
            scale = newScale;
        } catch (final AlgebraException | InvalidRotationMatrixException | RuntimeException e) {
            throw new InvalidTransformationMatrixException(e);
        }
    }

    /**
     * Indicates whether provided matrix is a valid metric transformation matrix, using
     * {@link #DEFAULT_MATRIX_THRESHOLD}.
     *
     * @param m matrix to be checked.
     * @return true if valid, false otherwise.
     */
    public static boolean isValidMatrix(final Matrix m) {
        return isValidMatrix(m, DEFAULT_MATRIX_THRESHOLD);
    }

    /**
     * Indicates whether provided matrix is a valid metric transformation matrix: it is 4x4, has affine form and
     * its normalized upper-left 3x3 block A satisfies A * A' = s^2 * I (a negative determinant yields a negative scale).
     *
     * @param m         matrix to be checked.
     * @param threshold relative threshold used to check the matrix.
     * @return true if valid, false otherwise.
     * @throws IllegalArgumentException if threshold is negative.
     */
    public static boolean isValidMatrix(final Matrix m, final double threshold) {
        return validLinearPart(m, threshold) != null;
    }

    /**
     * Indicates whether this transformation is Euclidean (scale equal to one), using
     * {@link #DEFAULT_MATRIX_THRESHOLD}.
     *
     * @return true if scale is one, false otherwise.
     */
    public boolean isEuclidean() {
        return isEuclidean(DEFAULT_MATRIX_THRESHOLD);
    }

    /**
     * Indicates whether this transformation is Euclidean, which happens when |scale - 1| is not greater than
     * provided threshold.
     *
     * @param threshold threshold used to compare the scale with one.
     * @return true if scale is one, false otherwise.
     * @throws IllegalArgumentException if threshold is negative.
     */
    public boolean isEuclidean(final double threshold) {
        if (threshold < 0.0) {
            throw new IllegalArgumentException();
        }
        return Math.abs(scale - 1.0) <= threshold;
    }

    /**
     * Converts this transformation into a Euclidean one, using {@link #DEFAULT_MATRIX_THRESHOLD}.
     *
     * @return new Euclidean transformation.
     * @throws InvalidTransformationMatrixException if scale is not one.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public EuclideanTransformation3D toEuclidean() throws InvalidTransformationMatrixException {
        return toEuclidean(DEFAULT_MATRIX_THRESHOLD);
    }

    /**
     * Converts this transformation into a Euclidean one.
     *
     * @param threshold threshold used to compare the scale with one.
     * @return new Euclidean transformation.
     * @throws InvalidTransformationMatrixException if |scale - 1| is greater than threshold.
     * @throws IllegalArgumentException             if threshold is negative.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public EuclideanTransformation3D toEuclidean(final double threshold) throws InvalidTransformationMatrixException {
        final var result = new EuclideanTransformation3D();
        toEuclidean(result, threshold);
        return result;
    }

    /**
     * Converts this transformation into a Euclidean one and stores the result in provided instance, using
     * {@link #DEFAULT_MATRIX_THRESHOLD}.
     *
     * @param result instance where the Euclidean transformation will be stored.
     * @throws InvalidTransformationMatrixException if scale is not one.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public void toEuclidean(final EuclideanTransformation3D result) throws InvalidTransformationMatrixException {
        toEuclidean(result, DEFAULT_MATRIX_THRESHOLD);
    }

    /**
     * Converts this transformation into a Euclidean one and stores the result in provided instance. The result
     * contains independent copies of the rotation and translation of this transformation.
     *
     * @param result    instance where the Euclidean transformation will be stored.
     * @param threshold threshold used to compare the scale with one.
     * @throws InvalidTransformationMatrixException if |scale - 1| is greater than threshold.
     * @throws IllegalArgumentException             if threshold is negative.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public void toEuclidean(final EuclideanTransformation3D result, final double threshold)
            throws InvalidTransformationMatrixException {
        if (!isEuclidean(threshold)) {
            throw new InvalidTransformationMatrixException();
        }
        result.setRotation(getRotation().combineAndReturnNew(Rotation3D.create()));
        result.setTranslation(getTranslation().clone());
        if (result instanceof MetricTransformation3D metricResult) {
            metricResult.setScale(DEFAULT_SCALE);
        }
    }

    /**
     * Combines this transformation with provided transformation.
     * The combination is equivalent to multiplying the matrix of this
     * transformation with the matrix of provided transformation.
     *
     * @param transformation transformation to be combined with.
     */
    @Override
    public void combine(final EuclideanTransformation3D transformation) {
        combine(transformation.toMetric(), this);
    }

    /**
     * Combines this transformation with provided transformation.
     * The combination is equivalent to multiplying the matrix of this
     * transformation with the matrix of provided transformation.
     *
     * @param transformation transformation to be combined with.
     */
    public void combine(final MetricTransformation3D transformation) {
        combine(transformation, this);
    }

    /**
     * Combines this transformation with provided transformation and returns
     * the result as a new transformation instance.
     * The combination is equivalent to multiplying the matrix of this
     * transformation with the matrix of provided transformation.
     *
     * @param transformation transformation to be combined with.
     * @return A new transformation resulting of the combination with this
     * transformation and provided transformation.
     */
    @Override
    public MetricTransformation3D combineAndReturnNew(final EuclideanTransformation3D transformation) {
        final var result = new MetricTransformation3D();
        combine(transformation.toMetric(), result);
        return result;
    }

    /**
     * Combines this transformation with provided transformation and returns
     * the result as a new transformation instance.
     * The combination is equivalent to multiplying the matrix of this
     * transformation with the matrix of provided transformation.
     *
     * @param transformation transformation to be combined with.
     * @return a new transformation resulting of the combination with this
     * transformation and provided transformation.
     */
    public MetricTransformation3D combineAndReturnNew(final MetricTransformation3D transformation) {

        final var result = new MetricTransformation3D();
        combine(transformation, result);
        return result;
    }

    /**
     * Estimates this transformation internal parameters by using 4
     * corresponding original and transformed points.
     *
     * @param inputPoint1  1st input point.
     * @param inputPoint2  2nd input point.
     * @param inputPoint3  3rd input point.
     * @param inputPoint4  4th input point.
     * @param outputPoint1 1st transformed point corresponding to 1st input
     *                     point.
     * @param outputPoint2 2nd transformed point corresponding to 2nd input
     *                     point.
     * @param outputPoint3 3rd transformed point corresponding to 3rd input
     *                     point.
     * @param outputPoint4 4th transformed point corresponding to 4th input
     *                     point.
     * @throws CoincidentPointsException raised if transformation cannot be
     *                                   estimated for some reason (point configuration degeneracy, duplicate
     *                                   points or numerical instabilities).
     */
    @Override
    public void setTransformationFromPoints(
            final Point3D inputPoint1, final Point3D inputPoint2, final Point3D inputPoint3, final Point3D inputPoint4,
            final Point3D outputPoint1, final Point3D outputPoint2, final Point3D outputPoint3,
            final Point3D outputPoint4) throws CoincidentPointsException {
        internalSetMetricTransformationFromPoints(inputPoint1, inputPoint2, inputPoint3, inputPoint4, outputPoint1,
                outputPoint2, outputPoint3, outputPoint4);
    }

    /**
     * Estimates this transformation internal parameters by using 4
     * corresponding original and transformed planes.
     * A minimum of 4 planes is required: three planes always meet at a single
     * point (or along a line), so the scale of the transformation cannot be
     * observed from them.
     * Planes are degenerate when their normals do not span the whole 3D space
     * (e.g. all of them parallel to the same direction) or when all of them pass
     * through the same point.
     * The sign of each output plane is irrelevant (planes are homogeneous), and
     * provided planes are not modified.
     *
     * @param inputPlane1  1st input plane.
     * @param inputPlane2  2nd input plane.
     * @param inputPlane3  3rd input plane.
     * @param inputPlane4  4th input plane.
     * @param outputPlane1 1st transformed plane corresponding to 1st input
     *                     plane.
     * @param outputPlane2 2nd transformed plane corresponding to 2nd input
     *                     plane.
     * @param outputPlane3 3rd transformed plane corresponding to 3rd input
     *                     plane.
     * @param outputPlane4 4th transformed plane corresponding to 4th input
     *                     plane.
     * @throws CoincidentPlanesException raised if transformation cannot be
     *                                   estimated for some reason (plane configuration degeneracy such as
     *                                   normals not spanning 3D space or all planes passing through the same
     *                                   point, or numerical instabilities).
     */
    public void setTransformationFromPlanes(
            final Plane inputPlane1, final Plane inputPlane2, final Plane inputPlane3, final Plane inputPlane4,
            final Plane outputPlane1, final Plane outputPlane2, final Plane outputPlane3,
            final Plane outputPlane4) throws CoincidentPlanesException {
        internalSetMetricTransformationFromPlanes(inputPlane1, inputPlane2, inputPlane3, inputPlane4, outputPlane1,
                outputPlane2, outputPlane3, outputPlane4);
    }

    /**
     * Estimates this transformation internal parameters by using 3
     * corresponding original and transformed planes.
     * Three planes always meet at a single point (or along a line), so the
     * scale cannot be observed from them: a Euclidean transformation (rotation
     * and translation) is estimated and the scale is reset to
     * {@link #DEFAULT_SCALE}. Use
     * {@link #setTransformationFromPlanes(Plane, Plane, Plane, Plane, Plane, Plane, Plane, Plane)}
     * to also estimate the scale.
     * If estimation fails, this transformation is left unchanged.
     *
     * @param inputPlane1  1st input plane.
     * @param inputPlane2  2nd input plane.
     * @param inputPlane3  3rd input plane.
     * @param outputPlane1 1st transformed plane corresponding to 1st input plane.
     * @param outputPlane2 2nd transformed plane corresponding to 2nd input plane.
     * @param outputPlane3 3rd transformed plane corresponding to 3rd input plane.
     * @throws CoincidentPlanesException raised if transformation cannot be estimated for some reason (plane
     *                                   configuration degeneracy, normals not spanning 3D space or numerical
     *                                   instabilities).
     */
    @Override
    public void setTransformationFromPlanes(
            final Plane inputPlane1, final Plane inputPlane2, final Plane inputPlane3, final Plane outputPlane1,
            final Plane outputPlane2, final Plane outputPlane3) throws CoincidentPlanesException {
        super.setTransformationFromPlanes(inputPlane1, inputPlane2, inputPlane3, outputPlane1, outputPlane2,
                outputPlane3);
        scale = DEFAULT_SCALE;
    }

    /**
     * Computes the inverse of this transformation and stores the result in
     * provided instance.
     *
     * @param result instance where inverse transformation will be stored.
     */
    protected void inverse(final MetricTransformation3D result) {
        // Transformation is as follows: x' = s*R* x + t
        // Then inverse transformation is: (1/s)*R* x' = (1/s) * R' * s * R * x +
        // (1/s) * R'*t = x + (1/s) * R'*t
        // --> x = (1/s) * R'*x' - (1/s) * R'*t
        super.inverse(result);
        final var translation = result.getTranslation();
        final var invScale = 1.0 / scale;
        ArrayUtils.multiplyByScalar(translation, invScale, translation);
        result.scale = invScale;
    }

    /**
     * Validates provided matrix and returns its normalized linear part, or null if not a similarity.
     *
     * @param m         matrix to be checked.
     * @param threshold relative threshold.
     * @return normalized linear part, or null if not valid.
     */
    private static Matrix validLinearPart(final Matrix m, final double threshold) {
        if (threshold < 0.0) {
            throw new IllegalArgumentException();
        }
        if (m.getRows() != HOM_COORDS || m.getColumns() != HOM_COORDS
                || !TransformationMatrixHelper.hasAffineForm(m, 3, threshold)) {
            return null;
        }

        try {
            final var a = TransformationMatrixHelper.normalizeByLastElement(m).getSubmatrix(0, 0, 2, 2);
            final var s = TransformationMatrixHelper.similarityScale(a, 3, threshold);
            return Double.isNaN(s) || s == 0.0 ? null : a;
        } catch (final RuntimeException ignore) {
            return null;
        }
    }

    /**
     * Combines this transformation with provided input transformation and
     * stores the result into provided output transformation.
     * The combination is equivalent to multiplying the matrix of this
     * transformation with the matrix of provided input transformation.
     *
     * @param inputTransformation  transformation to be combined with.
     * @param outputTransformation transformation where result will be stored.
     */
    private void combine(final MetricTransformation3D inputTransformation,
                         final MetricTransformation3D outputTransformation) {
        // combination in matrix representation is:
        // [s1*R1 t1] * [s2*R2 t2] = [s1*s2*R1*R2 + t1*0T  s1*R1*t2 + t1*1] = [s1*s2*R1*R2  s1*R1*t2 + t1]
        // [0T   1 ]    [0T    1 ]   [0T*s2*R2 + 1*0T      0T*t2 + 1*1    ]   [0T           1            ]

        try {
            // we do translation first, because this.rotation might change later
            final var r1 = getRotation().asInhomogeneousMatrix();
            final var t2 = Matrix.newFromArray(inputTransformation.getTranslation(), true);
            // this is R1 * t2
            r1.multiply(t2);
            r1.multiplyByScalar(this.scale);

            ArrayUtils.sum(r1.toArray(), this.getTranslation(), outputTransformation.getTranslation());

            outputTransformation.setRotation(this.getRotation().combineAndReturnNew(inputTransformation.getRotation()));

            outputTransformation.scale = this.scale * inputTransformation.scale;

        } catch (final WrongSizeException ignore) {
            // never happens
        }
    }

    /**
     * Estimates this transformation internal parameters by using 4
     * corresponding original and transformed points.
     *
     * @param inputPoint1  1st input point.
     * @param inputPoint2  2nd input point.
     * @param inputPoint3  3rd input point.
     * @param inputPoint4  4th input point.
     * @param outputPoint1 1st transformed point corresponding to 1st input
     *                     point.
     * @param outputPoint2 2nd transformed point corresponding to 2nd input
     *                     point.
     * @param outputPoint3 3rd transformed point corresponding to 3rd input
     *                     point.
     * @param outputPoint4 4th transformed point corresponding to 4th input
     *                     point.
     * @throws CoincidentPointsException raised if transformation cannot be
     *                                   estimated for some reason (point configuration degeneracy, duplicate
     *                                   points or numerical instabilities).
     */
    private void internalSetMetricTransformationFromPoints(
            final Point3D inputPoint1, final Point3D inputPoint2, final Point3D inputPoint3, final Point3D inputPoint4,
            final Point3D outputPoint1, final Point3D outputPoint2, final Point3D outputPoint3,
            final Point3D outputPoint4) throws CoincidentPointsException {
        final var inputPoints = new ArrayList<Point3D>();
        inputPoints.add(inputPoint1);
        inputPoints.add(inputPoint2);
        inputPoints.add(inputPoint3);
        inputPoints.add(inputPoint4);

        final var outputPoints = new ArrayList<Point3D>();
        outputPoints.add(outputPoint1);
        outputPoints.add(outputPoint2);
        outputPoints.add(outputPoint3);
        outputPoints.add(outputPoint4);

        final var estimator = new MetricTransformation3DEstimator(inputPoints, outputPoints);

        try {
            estimator.estimate(this);
        } catch (final LockedException | NotReadyException ignore) {
            // never thrown
        }
    }

    /**
     * Estimates this transformation internal parameters by using 4
     * corresponding original and transformed planes.
     *
     * @param inputPlane1  1st input plane.
     * @param inputPlane2  2nd input plane.
     * @param inputPlane3  3rd input plane.
     * @param inputPlane4  4th input plane.
     * @param outputPlane1 1st transformed plane corresponding to 1st input
     *                     plane.
     * @param outputPlane2 2nd transformed plane corresponding to 2nd input
     *                     plane.
     * @param outputPlane3 3rd transformed plane corresponding to 3rd input
     *                     plane.
     * @param outputPlane4 4th transformed plane corresponding to 4th input
     *                     plane.
     * @throws CoincidentPlanesException raised if transformation cannot be
     *                                   estimated for some reason (plane configuration degeneracy such as
     *                                   normals not spanning 3D space or all planes passing through the same
     *                                   point, or numerical instabilities).
     */
    private void internalSetMetricTransformationFromPlanes(
            final Plane inputPlane1, final Plane inputPlane2, final Plane inputPlane3, final Plane inputPlane4,
            final Plane outputPlane1, final Plane outputPlane2, final Plane outputPlane3,
            final Plane outputPlane4) throws CoincidentPlanesException {
        final var inputPlanes = List.of(inputPlane1, inputPlane2, inputPlane3, inputPlane4);
        final var outputPlanes = List.of(outputPlane1, outputPlane2, outputPlane3, outputPlane4);

        final var estimator = new PlaneCorrespondenceMetricTransformation3DEstimator(inputPlanes, outputPlanes);

        try {
            estimator.estimate(this);
        } catch (final LockedException | NotReadyException ignore) {
            // never thrown
        }
    }
}
