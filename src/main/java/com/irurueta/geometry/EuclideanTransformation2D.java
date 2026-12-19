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
import com.irurueta.geometry.estimators.EuclideanTransformation2DEstimator;
import com.irurueta.geometry.estimators.LineCorrespondenceEuclideanTransformation2DEstimator;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.io.Serializable;
import java.util.ArrayList;

/**
 * This class performs Euclidean transformations on 2D space.
 * Euclidean transformations include transformations related to rotations and
 * translations.
 * Scale cannot be modified on Euclidean scale.
 * <p>
 * A Euclidean transformation combines a rotation and a translation, preserving distances and angles, see
 * Hartley and Zisserman, Multiple View Geometry in Computer Vision, 2nd ed., Cambridge University Press,
 * 2003, section 2.4 (hierarchy of 2D transformations and its invariants). The mathematical details are
 * explained in the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html">Transformations</a>.
 */
@SuppressWarnings("DuplicatedCode")
public class EuclideanTransformation2D extends Transformation2D implements Serializable {

    /**
     * Constant indicating number of coordinates required in translation arrays.
     */
    public static final int NUM_TRANSLATION_COORDS = 2;

    /**
     * Constant defining number of homogeneous coordinates in 2D space.
     */
    public static final int HOM_COORDS = 3;

    /**
     * Default relative threshold used to determine whether a matrix represents a valid Euclidean transformation
     * (see {@link #isValidMatrix(Matrix, double)}).
     */
    public static final double DEFAULT_MATRIX_THRESHOLD = 1e-9;

    /**
     * 2D rotation to be performed on geometric objects.
     */
    private Rotation2D rotation;

    /**
     * 2D translation to be performed on geometric objects.
     * Translation is specified using inhomogeneous coordinates.
     */
    private double[] translation;

    /**
     * Empty constructor.
     * Creates transformation that has no effect.
     */
    public EuclideanTransformation2D() {
        rotation = new Rotation2D();
        translation = new double[NUM_TRANSLATION_COORDS];
    }

    /**
     * Creates transformation with provided rotation.
     *
     * @param rotation a 2D rotation.
     * @throws NullPointerException raised if provided rotation is null.
     */
    public EuclideanTransformation2D(final Rotation2D rotation) {
        if (rotation == null) {
            throw new NullPointerException();
        }

        this.rotation = rotation;
        translation = new double[NUM_TRANSLATION_COORDS];
    }

    /**
     * Creates transformation with provided 2D translation.
     *
     * @param translation Array indicating 2D translation using inhomogeneous
     *                    coordinates.
     * @throws NullPointerException     raised if provided array is null.
     * @throws IllegalArgumentException raised if length of array is not equal
     *                                  to NUM_TRANSLATION_COORDS.
     */
    public EuclideanTransformation2D(final double[] translation) {
        if (translation.length != NUM_TRANSLATION_COORDS) {
            throw new IllegalArgumentException();
        }

        rotation = new Rotation2D();
        this.translation = translation;
    }

    /**
     * Creates transformation with provided 2D rotation and translation.
     *
     * @param rotation    a 2D rotation.
     * @param translation array indicating 2D translation using inhomogeneous
     *                    coordinates.
     * @throws NullPointerException     raised if provided array is null.
     * @throws IllegalArgumentException Raised if length of array is not equal
     *                                  to NUM_TRANSLATION_COORDS.
     */
    public EuclideanTransformation2D(final Rotation2D rotation, final double[] translation) {
        if (rotation == null) {
            throw new NullPointerException();
        }
        if (translation.length != NUM_TRANSLATION_COORDS) {
            throw new IllegalArgumentException();
        }

        this.rotation = rotation;
        this.translation = translation;
    }

    /**
     * Creates transformation by estimating its internal values using provided 3
     * corresponding original and transformed points.
     *
     * @param inputPoint1  1st input point.
     * @param inputPoint2  2nd input point.
     * @param inputPoint3  3rd input point.
     * @param outputPoint1 1st transformed point corresponding to 1st input
     *                     point.
     * @param outputPoint2 2nd transformed point corresponding to 2nd input
     *                     point.
     * @param outputPoint3 3rd transformed point corresponding to 3rd input
     *                     point.
     * @throws CoincidentPointsException raised if transformation cannot be
     *                                   estimated for some reason (point configuration degeneracy, duplicate
     *                                   points or numerical instabilities).
     */
    public EuclideanTransformation2D(
            final Point2D inputPoint1, final Point2D inputPoint2, final Point2D inputPoint3, final Point2D outputPoint1,
            final Point2D outputPoint2, final Point2D outputPoint3) throws CoincidentPointsException {
        internalSetTransformationFromPoints(inputPoint1, inputPoint2, inputPoint3, outputPoint1, outputPoint2,
                outputPoint3);
    }

    /**
     * Creates transformation by estimating its internal values by using 3
     * corresponding original and transformed lines.
     * A minimum of 3 line correspondences is required: each line only constrains the component of the translation
     * along its normal, and the rotation is fixed (modulo the sign of each line) by the line directions, so 2 lines
     * (which meet in a single point) leave the transformation under-determined in the general case.
     * Degenerate configurations, such as parallel or coincident lines, lines concurrent at a single point or lines
     * located at infinity, make the estimation fail.
     * The sign of each output line is irrelevant (lines are homogeneous). Provided lines are not modified.
     *
     * @param inputLine1  1st input line.
     * @param inputLine2  2nd input line.
     * @param inputLine3  3rd input line.
     * @param outputLine1 1st transformed line corresponding to 1st input line.
     * @param outputLine2 2nd transformed line corresponding to 2nd input line.
     * @param outputLine3 3rd transformed line corresponding to 3rd input line.
     * @throws CoincidentLinesException raised if transformation cannot be estimated for some reason (line
     *                                  configuration degeneracy, duplicate lines or numerical instabilities).
     */
    public EuclideanTransformation2D(
            final Line2D inputLine1, final Line2D inputLine2, final Line2D inputLine3, final Line2D outputLine1,
            final Line2D outputLine2, final Line2D outputLine3) throws CoincidentLinesException {
        this();
        internalSetTransformationFromLines(inputLine1, inputLine2, inputLine3, outputLine1, outputLine2,
                outputLine3);
    }

    /**
     * Copy constructor. Makes an independent deep copy of provided transformation.
     *
     * @param other transformation to copy from.
     * @throws NullPointerException if provided transformation is {@code null}.
     */
    public EuclideanTransformation2D(final EuclideanTransformation2D other) {
        super();
        copyFrom(other);
    }

    /**
     * Returns 2D rotation assigned to this transformation.
     *
     * @return 2D rotation.
     */
    public Rotation2D getRotation() {
        return rotation;
    }

    /**
     * Creates a deep copy of this transformation.
     *
     * @return a new transformation of the same class with the same state.
     */
    @Override
    public EuclideanTransformation2D copy() {
        return new EuclideanTransformation2D(this);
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
    public void copyFrom(final Transformation2D other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("other must be of the same class as this transformation");
        }
        final var source = (EuclideanTransformation2D) other;
        rotation = source.rotation != null ? source.rotation.copy() : null;
        translation = source.translation != null ? source.translation.clone() : null;
    }

    /**
     * Sets 2D rotation for this transformation.
     *
     * @param rotation a 2D rotation.
     * @throws NullPointerException raised if provided rotation is null.
     */
    public void setRotation(final Rotation2D rotation) {
        if (rotation == null) {
            throw new NullPointerException();
        }
        this.rotation = rotation;
    }

    /**
     * Adds provided rotation to current rotation assigned to this
     * transformation.
     *
     * @param rotation 2D rotation to be added.
     */
    public void addRotation(final Rotation2D rotation) {
        this.rotation.combine(rotation);
    }

    /**
     * Returns 2D translation assigned to this transformation as an array
     * expressed in inhomogeneous coordinates.
     *
     * @return 2D translation array.
     */
    public double[] getTranslation() {
        return translation;
    }

    /**
     * Sets 2D translation assigned to this transformation as an array expressed
     * in inhomogeneous coordinates.
     *
     * @param translation 2D translation array.
     * @throws IllegalArgumentException Raised if provided array does not have
     *                                  length equal to NUM_TRANSLATION_COORDS.
     */
    public void setTranslation(final double[] translation) {
        if (translation.length != NUM_TRANSLATION_COORDS) {
            throw new IllegalArgumentException();
        }

        this.translation = translation;
    }

    /**
     * Sets x, y coordinates of translation to be made by this transformation.
     *
     * @param translationX translation x coordinate to be set.
     * @param translationY translation y coordinate to be set.
     */
    public void setTranslation(final double translationX, final double translationY) {
        translation[0] = translationX;
        translation[1] = translationY;
    }

    /**
     * Sets x, y coordinates of translation to be made by this transformation.
     *
     * @param translation translation to be set.
     */
    public void setTranslation(final Point2D translation) {
        setTranslation(translation.getInhomX(), translation.getInhomY());
    }

    /**
     * Adds provided translation to current translation on this transformation.
     * Provided translation must be expressed as an array of inhomogeneous
     * coordinates.
     *
     * @param translation 2D translation array.
     * @throws IllegalArgumentException Raised if provided array does not have
     *                                  length equal to NUM_TRANSLATION_COORDS.
     */
    public void addTranslation(final double[] translation) {
        ArrayUtils.sum(this.translation, translation, this.translation);
    }

    /**
     * Adds provided coordinates to current translation assigned to this
     * transformation.
     *
     * @param translationX x coordinate to be added to current translation.
     * @param translationY y coordinate to be added to current translation.
     */
    public void addTranslation(final double translationX, final double translationY) {
        translation[0] += translationX;
        translation[1] += translationY;
    }

    /**
     * Adds provided coordinates to current translation assigned to this
     * transformation.
     *
     * @param translation x, y coordinates to be added to current translation.
     */
    public void addTranslation(final Point2D translation) {
        addTranslation(translation.getInhomX(), translation.getInhomY());
    }

    /**
     * Returns current x coordinate translation assigned to this transformation.
     *
     * @return X coordinate translation.
     */
    public double getTranslationX() {
        return translation[0];
    }

    /**
     * Sets x coordinate translation to be made by this transformation.
     *
     * @param translationX X coordinate translation to be set.
     */
    public void setTranslationX(final double translationX) {
        translation[0] = translationX;
    }

    /**
     * Returns current y coordinate translation assigned to this transformation.
     *
     * @return Y coordinate translation.
     */
    public double getTranslationY() {
        return translation[1];
    }

    /**
     * Sets y coordinate translation to be made by this transformation.
     *
     * @param translationY Y coordinate translation to be set.
     */
    public void setTranslationY(final double translationY) {
        translation[1] = translationY;
    }

    /**
     * Gets x, y coordinates of translation to be made by this transformation
     * as a new point.
     *
     * @return a new point containing translation coordinates.
     */
    public Point2D getTranslationPoint() {
        final var out = Point2D.create();
        getTranslationPoint(out);
        return out;
    }

    /**
     * Gets x, y coordinates of translation to be made by this transformation
     * and stores them into provided point.
     *
     * @param out point where translation coordinates will be stored.
     */
    public void getTranslationPoint(final Point2D out) {
        out.setInhomogeneousCoordinates(translation[0], translation[1]);
    }

    /**
     * Adds provided x coordinate to current translation assigned to this
     * transformation.
     *
     * @param translationX X coordinate to be added to current translation.
     */
    public void addTranslationX(final double translationX) {
        translation[0] += translationX;
    }

    /**
     * Adds provided y coordinate to current translation assigned to this
     * transformation.
     *
     * @param translationY Y coordinate to be added to current translation.
     */
    public void addTranslationY(final double translationY) {
        translation[1] += translationY;
    }

    /**
     * Represents this transformation as a 3x3 matrix.
     * A point can be transformed as T * p, where T is the transformation matrix
     * and p is a point expressed as an homogeneous vector.
     *
     * @return This transformation in matrix form.
     */
    @Override
    public Matrix asMatrix() {
        Matrix m = null;
        try {
            m = new Matrix(HOM_COORDS, HOM_COORDS);
            asMatrix(m);
        } catch (final WrongSizeException ignore) {
            // never happens
        }
        return m;
    }

    /**
     * Represents this transformation as a 3x3 matrix and stores the result in
     * provided instance.
     *
     * @param m instance where transformation matrix will be stored.
     * @throws IllegalArgumentException raised if provided instance is not a 3x3
     *                                  matrix.
     */
    @Override
    public void asMatrix(final Matrix m) {
        if (m.getRows() != HOM_COORDS || m.getColumns() != HOM_COORDS) {
            throw new IllegalArgumentException();
        }

        m.initialize(0.0);

        // set rotation
        m.setSubmatrix(0, 0, Rotation2D.ROTATION2D_INHOM_MATRIX_ROWS - 1,
                Rotation2D.ROTATION2D_INHOM_MATRIX_COLS - 1, rotation.asInhomogeneousMatrix());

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
    public void transform(final Point2D inputPoint, final Point2D outputPoint) {
        inputPoint.normalize();
        rotation.rotate(inputPoint, outputPoint);
        outputPoint.setInhomogeneousCoordinates(outputPoint.getInhomX() + translation[0],
                outputPoint.getInhomY() + translation[1]);
    }

    /**
     * Transforms a conic using this transformation and stores the result into
     * provided output conic.
     *
     * @param inputConic  conic to be transformed.
     * @param outputConic instance where data of transformed conic will be
     *                    stored.
     * @throws NonSymmetricMatrixException raised if due to numerical precision
     *                                     the resulting output conic matrix is not considered to be symmetric.
     */
    @Override
    public void transform(final Conic inputConic, final Conic outputConic) throws NonSymmetricMatrixException {
        // point' * conic * point = 0
        // point' * T' * transformedConic * T * point = 0
        // where:
        // - transformedPoint = T * point

        // Hence:
        // transformedConic = T^-1' * conic * T^-1

        inputConic.normalize();

        final var c = inputConic.asMatrix();
        final var invT = inverseAndReturnNew().asMatrix();
        outputConic.setParameters(TransformationMatrixHelper.transformQuadricMatrix(c, invT));
    }

    /**
     * Transforms a dual conic using this transformation and stores the result
     * into provided output dual conic.
     *
     * @param inputDualConic  dual conic to be transformed.
     * @param outputDualConic instance where data of transformed dual conic will
     *                        be stored.
     * @throws NonSymmetricMatrixException raised if due to numerical precision
     *                                     the resulting output dual conic matrix is not considered to be symmetric.
     */
    @Override
    public void transform(final DualConic inputDualConic, final DualConic outputDualConic)
            throws NonSymmetricMatrixException {
        // line' * dualConic * line = 0
        // line' * T^-1 * T * dualConic * T' * T^-1'* line

        // Hence:
        // transformed plane: T^-1'* line
        // transformed dual quadric: T * dualQuadric * T'

        inputDualConic.normalize();

        final var dualC = inputDualConic.asMatrix();
        outputDualConic.setParameters(TransformationMatrixHelper.transformDualQuadricMatrix(asMatrix(), dualC, true));
    }

    /**
     * Transforms provided input line using this transformation and stores the
     * result into provided output line instance.
     *
     * @param inputLine  line to be transformed.
     * @param outputLine instance where data of transformed line will be stored.
     */
    @Override
    public void transform(final Line2D inputLine, final Line2D outputLine) {
        // line' * point = 0 --> line' * T^-1 * T * point
        // (line' * T^-1)*(T*point) = (T^-1'*line)'*(T*point)
        // where:
        // - transformedLine = T^-1'*line
        // - transformedPoint = T*point

        inputLine.normalize();

        final var invT = inverseAndReturnNew().asMatrix();
        outputLine.setParameters(TransformationMatrixHelper.transformHyperplane(invT, inputLine.asArray(), true));
    }

    /**
     * Converts this transformation into a metric transformation.
     *
     * @return this transformation converted into a metric transformation.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public MetricTransformation2D toMetric() {
        return new MetricTransformation2D(rotation, translation, MetricTransformation2D.DEFAULT_SCALE);
    }

    /**
     * Converts this transformation into a metric transformation and stores the result in provided instance.
     * The result has a default scale and contains independent copies of the rotation and translation of this
     * transformation.
     *
     * @param result instance where the metric transformation will be stored.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public void toMetric(final MetricTransformation2D result) {
        result.setRotation(new Rotation2D(rotation));
        result.setTranslation(translation.clone());
        result.setScale(MetricTransformation2D.DEFAULT_SCALE);
    }

    /**
     * Converts this transformation into an affine transformation.
     *
     * @return this transformation converted into an affine transformation.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public AffineTransformation2D toAffine() {
        final var result = new AffineTransformation2D();
        toAffine(result);
        return result;
    }

    /**
     * Converts this transformation into an affine transformation and stores the result in provided instance.
     * The result contains independent copies of the rotation and translation of this transformation.
     *
     * @param result instance where the affine transformation will be stored.
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public void toAffine(final AffineTransformation2D result) {
        result.setA(rotation.asInhomogeneousMatrix());
        result.setTranslation(translation.clone());
    }

    /**
     * Converts this transformation into a projective transformation.
     *
     * @return this transformation converted into a projective transformation.
     */
    public ProjectiveTransformation2D toProjective() {
        final var result = new ProjectiveTransformation2D();
        toProjective(result);
        return result;
    }

    /**
     * Converts this transformation into a projective transformation and stores the result in provided instance.
     * The result does not share any state with this transformation.
     *
     * @param result instance where the projective transformation will be stored.
     */
    public void toProjective(final ProjectiveTransformation2D result) {
        result.setT(asMatrix());
        result.normalize();
    }

    /**
     * Sets the rotation and translation of this transformation from provided 3x3 homogeneous matrix, using
     * {@link #DEFAULT_MATRIX_THRESHOLD}.
     *
     * @param m homogeneous transformation matrix.
     * @throws InvalidTransformationMatrixException if the matrix is not a valid Euclidean transformation matrix.
     * @see #isValidMatrix(Matrix)
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public void fromMatrix(final Matrix m) throws InvalidTransformationMatrixException {
        fromMatrix(m, DEFAULT_MATRIX_THRESHOLD);
    }

    /**
     * Sets the rotation and translation of this transformation from provided 3x3 homogeneous matrix.
     * The matrix is normalized by its last element, and must have affine form (last row equal to [0 0 1]), and
     * its upper-left 2x2 block A must be a rotation (A * A' = I and positive determinant, so that scale is one and
     * reflections are rejected).
     *
     * @param m         homogeneous transformation matrix.
     * @param threshold relative threshold used to check the matrix.
     * @throws InvalidTransformationMatrixException if the matrix is not a valid Euclidean transformation matrix.
     * @throws IllegalArgumentException             if threshold is negative.
     * @see #isValidMatrix(Matrix, double)
     * @see <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html#converting-transformations">Converting between transformations</a>
     */
    public void fromMatrix(final Matrix m, final double threshold) throws InvalidTransformationMatrixException {
        if (threshold < 0.0) {
            throw new IllegalArgumentException();
        }
        if (!isValidMatrix(m, threshold)) {
            throw new InvalidTransformationMatrixException();
        }

        try {
            final var normalized = TransformationMatrixHelper.normalizeByLastElement(m);
            final var a = normalized.getSubmatrix(0, 0, 1, 1);
            final var scale = TransformationMatrixHelper.similarityScale(a, 2, threshold);
            final var newRotation = new Rotation2D();
            newRotation.fromMatrix(TransformationMatrixHelper.closestRotation(a, scale), threshold);

            rotation = newRotation;
            translation = new double[]{normalized.getElementAt(0, 2), normalized.getElementAt(1, 2)};
        } catch (final AlgebraException | InvalidRotationMatrixException | RuntimeException e) {
            throw new InvalidTransformationMatrixException(e);
        }
    }

    /**
     * Indicates whether provided matrix is a valid Euclidean transformation matrix, using
     * {@link #DEFAULT_MATRIX_THRESHOLD}.
     *
     * @param m matrix to be checked.
     * @return true if valid, false otherwise.
     */
    public static boolean isValidMatrix(final Matrix m) {
        return isValidMatrix(m, DEFAULT_MATRIX_THRESHOLD);
    }

    /**
     * Indicates whether provided matrix is a valid Euclidean transformation matrix: it is 3x3, has affine form,
     * and its normalized upper-left 2x2 block is orthonormal with positive determinant (scale one).
     *
     * @param m         matrix to be checked.
     * @param threshold relative threshold used to check the matrix.
     * @return true if valid, false otherwise.
     * @throws IllegalArgumentException if threshold is negative.
     */
    public static boolean isValidMatrix(final Matrix m, final double threshold) {
        if (threshold < 0.0) {
            throw new IllegalArgumentException();
        }
        if (m.getRows() != HOM_COORDS || m.getColumns() != HOM_COORDS
                || !TransformationMatrixHelper.hasAffineForm(m, 2, threshold)) {
            return false;
        }

        try {
            final var a = TransformationMatrixHelper.normalizeByLastElement(m).getSubmatrix(0, 0, 1, 1);
            final var scale = TransformationMatrixHelper.similarityScale(a, 2, threshold);
            return Double.isFinite(scale) && Math.abs(scale - 1.0) <= threshold;
        } catch (final RuntimeException ignore) {
            return false;
        }
    }

    /**
     * Inverses this transformation.
     */
    public void inverse() {
        inverse(this);
    }

    /**
     * Computes the inverse of this transformation and returns the result as a
     * new transformation instance.
     *
     * @return inverse transformation.
     */
    public Transformation2D inverseAndReturnNew() {
        final var result = new EuclideanTransformation2D();
        inverse(result);
        return result;
    }

    /**
     * Combines this transformation with provided transformation.
     * The combination is equivalent to multiplying the matrix of this
     * transformation with the matrix of provided transformation.
     *
     * @param transformation transformation to be combined with.
     */
    public void combine(final EuclideanTransformation2D transformation) {
        combine(transformation, this);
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
    public EuclideanTransformation2D combineAndReturnNew(final EuclideanTransformation2D transformation) {

        final var result = new EuclideanTransformation2D();
        combine(transformation, result);
        return result;
    }

    /**
     * Estimates this transformation internal parameters by using 3
     * corresponding original and transformed points.
     *
     * @param inputPoint1  1st input point.
     * @param inputPoint2  2nd input point.
     * @param inputPoint3  3rd input point.
     * @param outputPoint1 1st transformed point corresponding to 1st input
     *                     point.
     * @param outputPoint2 2nd transformed point corresponding to 2nd input
     *                     point.
     * @param outputPoint3 3rd transformed point corresponding to 3rd input
     *                     point.
     * @throws CoincidentPointsException raised if transformation cannot be
     *                                   estimated for some reason (point configuration degeneracy, duplicate
     *                                   points or numerical instabilities).
     */
    public void setTransformationFromPoints(
            final Point2D inputPoint1, final Point2D inputPoint2, final Point2D inputPoint3, final Point2D outputPoint1,
            final Point2D outputPoint2, final Point2D outputPoint3) throws CoincidentPointsException {
        internalSetTransformationFromPoints(inputPoint1, inputPoint2, inputPoint3, outputPoint1, outputPoint2,
                outputPoint3);
    }

    /**
     * Estimates this transformation internal parameters by using 3
     * corresponding original and transformed lines.
     * A minimum of 3 line correspondences is required: each line only constrains the component of the translation
     * along its normal, and the rotation is fixed (modulo the sign of each line) by the line directions, so 2 lines
     * (which meet in a single point) leave the transformation under-determined in the general case.
     * Degenerate configurations, such as parallel or coincident lines, lines concurrent at a single point or lines
     * located at infinity, make the estimation fail.
     * The sign of each output line is irrelevant (lines are homogeneous). Provided lines are not modified.
     *
     * @param inputLine1  1st input line.
     * @param inputLine2  2nd input line.
     * @param inputLine3  3rd input line.
     * @param outputLine1 1st transformed line corresponding to 1st input line.
     * @param outputLine2 2nd transformed line corresponding to 2nd input line.
     * @param outputLine3 3rd transformed line corresponding to 3rd input line.
     * @throws CoincidentLinesException raised if transformation cannot be estimated for some reason (line
     *                                  configuration degeneracy, duplicate lines or numerical instabilities).
     */
    public void setTransformationFromLines(
            final Line2D inputLine1, final Line2D inputLine2, final Line2D inputLine3, final Line2D outputLine1,
            final Line2D outputLine2, final Line2D outputLine3) throws CoincidentLinesException {
        internalSetTransformationFromLines(inputLine1, inputLine2, inputLine3, outputLine1, outputLine2,
                outputLine3);
    }

    /**
     * Computes the inverse of this transformation and stores the result in
     * provided instance.
     *
     * @param result instance where inverse transformation will be stored.
     */
    protected void inverse(final EuclideanTransformation2D result) {
        // Transformation is as follows: x' = R* x + t
        // Then inverse transformation is: R* x' = R' * R * x + R'*t = x + R'*t
        // --> x = R'*x' - R'*t

        // reverse rotation
        result.rotation = rotation.inverseRotation();

        // reverse translation
        final var t = Matrix.newFromArray(translation, true);
        t.multiplyByScalar(-1.0);
        final var invRot = result.rotation.asInhomogeneousMatrix();
        try {
            invRot.multiply(t);
        } catch (final WrongSizeException ignore) {
            // never happens
        }

        result.translation = invRot.toArray();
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
    private void combine(
            final EuclideanTransformation2D inputTransformation, final EuclideanTransformation2D outputTransformation) {
        // combination in matrix representation is:
        // [R1 t1] * [R2 t2] = [R1*R2 + t1*0T  R1*t2 + t1*1] = [R1*R2 R1*t2 + t1]
        // [0T 1 ]   [0T 1 ]   [0T*R2 + 1*0T   0T*t2 + 1*1 ]   [0T    1         ]

        try {
            // we do translation first, because this.rotation might change later
            final var r1 = this.rotation.asInhomogeneousMatrix();
            final var t2 = Matrix.newFromArray(inputTransformation.translation, true);
            // this is R1 * t2
            r1.multiply(t2);

            ArrayUtils.sum(r1.toArray(), this.translation, outputTransformation.translation);

            outputTransformation.rotation = this.rotation.combineAndReturnNew(inputTransformation.rotation);

        } catch (final WrongSizeException ignore) {
            // never happens
        }
    }

    /**
     * Estimates this transformation internal parameters by using 3
     * corresponding original and transformed points.
     *
     * @param inputPoint1  1st input point.
     * @param inputPoint2  2nd input point.
     * @param inputPoint3  3rd input point.
     * @param outputPoint1 1st transformed point corresponding to 1st input
     *                     point.
     * @param outputPoint2 2nd transformed point corresponding to 2nd input
     *                     point.
     * @param outputPoint3 3rd transformed point corresponding to 3rd input
     *                     point.
     * @throws CoincidentPointsException raised if transformation cannot be
     *                                   estimated for some reason (point configuration degeneracy, duplicate
     *                                   points or numerical instabilities).
     */
    private void internalSetTransformationFromPoints(
            final Point2D inputPoint1, final Point2D inputPoint2, final Point2D inputPoint3, final Point2D outputPoint1,
            final Point2D outputPoint2, final Point2D outputPoint3) throws CoincidentPointsException {
        final var inputPoints = new ArrayList<Point2D>();
        inputPoints.add(inputPoint1);
        inputPoints.add(inputPoint2);
        inputPoints.add(inputPoint3);

        final var outputPoints = new ArrayList<Point2D>();
        outputPoints.add(outputPoint1);
        outputPoints.add(outputPoint2);
        outputPoints.add(outputPoint3);

        final var estimator = new EuclideanTransformation2DEstimator(inputPoints, outputPoints);

        try {
            estimator.estimate(this);
        } catch (final LockedException | NotReadyException ignore) {
            // never thrown
        }
    }

    /**
     * Estimates this transformation internal parameters by using 3
     * corresponding original and transformed lines.
     * A minimum of 3 line correspondences is required: each line only constrains the component of the translation
     * along its normal, and the rotation is fixed (modulo the sign of each line) by the line directions, so 2 lines
     * (which meet in a single point) leave the transformation under-determined in the general case.
     * Degenerate configurations, such as parallel or coincident lines, lines concurrent at a single point or lines
     * located at infinity, make the estimation fail.
     * The sign of each output line is irrelevant (lines are homogeneous). Provided lines are not modified.
     *
     * @param inputLine1  1st input line.
     * @param inputLine2  2nd input line.
     * @param inputLine3  3rd input line.
     * @param outputLine1 1st transformed line corresponding to 1st input line.
     * @param outputLine2 2nd transformed line corresponding to 2nd input line.
     * @param outputLine3 3rd transformed line corresponding to 3rd input line.
     * @throws CoincidentLinesException raised if transformation cannot be estimated for some reason (line
     *                                  configuration degeneracy, duplicate lines or numerical instabilities).
     */
    private void internalSetTransformationFromLines(
            final Line2D inputLine1, final Line2D inputLine2, final Line2D inputLine3, final Line2D outputLine1,
            final Line2D outputLine2, final Line2D outputLine3) throws CoincidentLinesException {
        final var inputLines = new ArrayList<Line2D>();
        inputLines.add(inputLine1);
        inputLines.add(inputLine2);
        inputLines.add(inputLine3);

        final var outputLines = new ArrayList<Line2D>();
        outputLines.add(outputLine1);
        outputLines.add(outputLine2);
        outputLines.add(outputLine3);

        final var estimator = new LineCorrespondenceEuclideanTransformation2DEstimator(inputLines, outputLines);

        try {
            estimator.estimate(this);
        } catch (final LockedException | NotReadyException ignore) {
            // never thrown
        }
    }
}
