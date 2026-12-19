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
import com.irurueta.algebra.Complex;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.polynomials.Polynomial;
import com.irurueta.numerical.roots.BrentSingleRootEstimator;
import com.irurueta.numerical.roots.LaguerrePolynomialRootsEstimator;

import java.io.Serializable;
import java.util.Arrays;

/**
 * This class contains the implementation of a quadric.
 */
@SuppressWarnings("DuplicatedCode")
public class Quadric extends BaseQuadric implements Serializable {

    /**
     * Number of inhomogeneous coordinates of a 3D point.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Minimum absolute value of a denominator (1 + lambda * eigenvalue) for it
     * to be considered non-zero when computing closest points.
     */
    private static final double POLE_THRESHOLD = 1e-10;

    /**
     * Threshold, relative to the size of the query point in the canonical
     * frame, to consider that a component of the query point along a principal
     * axis vanishes (hard case).
     */
    private static final double HARD_CASE_THRESHOLD = 1e-9;

    /**
     * Relative threshold of the residual of the quadric equation to accept a
     * candidate closest point obtained from a root of the polynomial in the
     * Lagrange multiplier.
     */
    private static final double RESIDUAL_THRESHOLD = 1e-6;

    /**
     * Threshold, relative to the largest absolute eigenvalue, to consider that
     * an eigenvalue of the quadratic part of a quadric vanishes (paraboloids
     * and cylinders). It is only slightly above the rounding error of the
     * eigen-decomposition, so that very elongated (but valid) ellipsoids and
     * hyperboloids, with ratios between semi-axes up to about 1e6, are not
     * mistaken for cylinders.
     */
    private static final double NULL_EIGENVALUE_THRESHOLD = 1e-13;

    /**
     * Minimum relative threshold used to detect degenerate quadrics and
     * paraboloids. Smaller user thresholds (including zero) are raised to this
     * value, since the tests they are used in are always affected by rounding
     * errors (e.g. the linear term along the axis of a rotated and translated
     * cylinder never vanishes exactly).
     */
    private static final double MIN_DEGENERACY_THRESHOLD = 1e-13;

    /**
     * Relative threshold to consider that two eigenvalues are repeated
     * (quadrics of revolution and spheres). It is independent of the threshold
     * provided by the user to detect degenerate quadrics, since merging
     * eigenvalues changes the quadric whose closest point is computed, so it
     * must only absorb rounding errors.
     */
    private static final double REPEATED_EIGENVALUE_THRESHOLD = 1e-12;

    /**
     * Relative threshold to discard leading coefficients of the polynomial in
     * the Lagrange multiplier that vanish because of rounding errors. Leading
     * coefficients are products of eigenvalues, which may legitimately be very
     * small for elongated quadrics, so only coefficients that are negligible
     * at double precision are discarded.
     */
    private static final double POLYNOMIAL_TRIM_THRESHOLD = 1e-60;

    /**
     * Relative threshold of the imaginary part of a root of the polynomial in
     * the Lagrange multiplier to consider such root as real.
     */
    private static final double IMAGINARY_ROOT_THRESHOLD = 1e-6;

    /**
     * Number of Newton iterations used to polish roots of the polynomial in the
     * Lagrange multiplier and to polish the closest point.
     */
    private static final int POLISH_ITERATIONS = 3;

    /**
     * Shift of the variable of the polynomial in the Lagrange multiplier used
     * to estimate its roots again when Laguerre's method fails to converge.
     */
    private static final double ROOT_SHIFT = 0.5;

    /**
     * Relative threshold (with respect to the sum of the absolute values of its
     * terms) of the value of the polynomial in the Lagrange multiplier at a
     * critical point to consider it a multiple root, when real roots are found
     * by isolation and bracketing.
     */
    private static final double TOUCHING_ROOT_THRESHOLD = 1e-12;

    /**
     * Maximum number of Newton iterations used to refine candidate stationary
     * points on the Lagrange system.
     */
    private static final int NEWTON_ITERATIONS = 10;

    /**
     * Relative threshold of the squared Newton step to stop refining a
     * stationary point.
     */
    private static final double NEWTON_STEP_THRESHOLD = 1e-30;

    /**
     * Maximum number of sweeps of the Jacobi eigenvalue algorithm.
     */
    private static final int MAX_JACOBI_SWEEPS = 50;

    /**
     * Relative threshold of the off-diagonal terms to stop the Jacobi
     * eigenvalue algorithm.
     */
    private static final double JACOBI_THRESHOLD = 1e-32;

    /**
     * Position of the length of the canonical frame in the array returned by
     * {@link #computeCanonicalForm(double[], double[], double, double)}.
     */
    private static final int CANONICAL_LENGTH_POS = 3;

    /**
     * Position of the first eigenvalue in the canonical frame in the array
     * returned by {@link #computeCanonicalForm(double[], double[], double, double)}.
     */
    private static final int CANONICAL_EIGENVALUES_POS = 4;

    /**
     * Position of the first component of the linear term in the canonical frame
     * in the array returned by
     * {@link #computeCanonicalForm(double[], double[], double, double)}.
     */
    private static final int CANONICAL_LINEAR_POS = 7;

    /**
     * Position of the constant term in the canonical frame in the array
     * returned by {@link #computeCanonicalForm(double[], double[], double, double)}.
     */
    private static final int CANONICAL_CONSTANT_POS = 10;

    /**
     * Length of the array returned by
     * {@link #computeCanonicalForm(double[], double[], double, double)}.
     */
    private static final int CANONICAL_LENGTH = 11;

    /**
     * Constructor.
     */
    public Quadric() {
        super();
    }

    /**
     * Constructor of this class. This constructor accepts every parameter
     * describing a quadric (parameters a, b, c, d, e, f, g, h, i, j).
     *
     * @param a Parameter A of the quadric.
     * @param b Parameter B of the quadric.
     * @param c Parameter C of the quadric.
     * @param d Parameter D of the quadric.
     * @param e Parameter E of the quadric.
     * @param f Parameter F of the quadric.
     * @param g Parameter G of the quadric.
     * @param h Parameter H of the quadric.
     * @param i Parameter I of the quadric.
     * @param j Parameter J of the quadric.
     */
    public Quadric(final double a, final double b, final double c, final double d, final double e, final double f,
                   final double g, final double h, final double i, final double j) {
        super(a, b, c, d, e, f, g, h, i, j);
    }

    /**
     * Constructor of this class. This constructor accepts a Matrix describing
     * a quadric.
     *
     * @param m Matrix describing a quadric 4x4 Matrix describing the quadric.
     * @throws IllegalArgumentException    Raised when the size of the matrix is
     *                                     not 4x4.
     * @throws NonSymmetricMatrixException Raised when the quadric matrix is not
     *                                     symmetric.
     */
    public Quadric(final Matrix m) throws NonSymmetricMatrixException {
        super(m);
    }

    /**
     * Copy constructor. Creates a copy of provided quadric, including its normalization flag.
     *
     * @param other quadric to copy from.
     * @throws NullPointerException if {@code other} is {@code null}.
     */
    public Quadric(final Quadric other) {
        super();
        copyFrom(other);
    }

    /**
     * Creates quadric where provided points are contained (are locus).
     *
     * @param point1 1st point.
     * @param point2 2nd point.
     * @param point3 3rd point.
     * @param point4 4th point.
     * @param point5 5th point.
     * @param point6 6th point.
     * @param point7 7th point.
     * @param point8 8th point.
     * @param point9 9th point.
     * @throws CoincidentPointsException Raised if points are coincident or
     *                                   produce a degenerated configuration.
     */
    public Quadric(final Point3D point1, final Point3D point2, final Point3D point3, final Point3D point4,
                   final Point3D point5, final Point3D point6, final Point3D point7, final Point3D point8,
                   final Point3D point9) throws CoincidentPointsException {
        setParametersFromPoints(point1, point2, point3, point4, point5, point6, point7, point8, point9);
    }

    /**
     * Creates a copy of this quadric.
     *
     * @return a new quadric with the same state.
     */
    @Override
    public Quadric copy() {
        return new Quadric(this);
    }

    /**
     * Checks if the given point is locus (lies within) this quadric.
     *
     * @param point     Point to be checked.
     * @param threshold Threshold of distance to determine whether the point
     *                  is locus of the quadric or not. Threshold might be needed because of
     *                  machine precision. If not provided DEFAULT_LOCUS_THRESHOLD will be used
     *                  instead.
     * @return True if the point lies within this quadric, false otherwise.
     * @throws IllegalArgumentException Raised if threshold is negative.
     */
    public boolean isLocus(final Point3D point, final double threshold) {
        if (threshold < MIN_THRESHOLD) {
            throw new IllegalArgumentException();
        }

        try {
            normalize();
            final var q = asMatrix();
            final var homPoint = new Matrix(Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            point.normalize();
            homPoint.setElementAt(0, 0, point.getHomX());
            homPoint.setElementAt(1, 0, point.getHomY());
            homPoint.setElementAt(2, 0, point.getHomZ());
            homPoint.setElementAt(3, 0, point.getHomW());
            final var locusMatrix = homPoint.transposeAndReturnNew();
            locusMatrix.multiply(q);
            locusMatrix.multiply(homPoint);

            return Math.abs(locusMatrix.getElementAt(0, 0)) < threshold;
        } catch (final WrongSizeException e) {
            return false;
        }
    }

    /**
     * Checks if the given point is locus (lies within) this quadric.
     *
     * @param point Point to be checked.
     * @return True if the point lies within this conic, false otherwise
     * @see #isLocus(Point3D, double)
     */
    public boolean isLocus(final Point3D point) {
        return isLocus(point, DEFAULT_LOCUS_THRESHOLD);
    }

    /**
     * Computes the angle between two 3D points using this quadric as a geometry
     * base.
     *
     * @param pointA First point.
     * @param pointB Second point.
     * @return Angle between provided points given in radians.
     */
    public double angleBetweenPoints(final Point3D pointA, final Point3D pointB) {
        try {
            // retrieve quadric as matrix
            final var q = asMatrix();
            final var transHomPointA = new Matrix(1, Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH);
            pointA.normalize();
            transHomPointA.setElementAt(0, 0, pointA.getHomX());
            transHomPointA.setElementAt(0, 1, pointA.getHomY());
            transHomPointA.setElementAt(0, 2, pointA.getHomZ());
            transHomPointA.setElementAt(0, 3, pointA.getHomW());

            final var tmp = transHomPointA.multiplyAndReturnNew(q);
            // This is
            // homPointA' * Q * homPointA
            tmp.multiply(transHomPointA.transposeAndReturnNew());

            final var normA = tmp.getElementAt(0, 0);

            final var homPointB = new Matrix(Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            pointB.normalize();
            homPointB.setElementAt(0, 0, pointB.getHomX());
            homPointB.setElementAt(1, 0, pointB.getHomY());
            homPointB.setElementAt(2, 0, pointB.getHomZ());
            homPointB.setElementAt(3, 0, pointB.getHomW());

            homPointB.transpose(tmp);
            tmp.multiply(q);
            tmp.multiply(homPointB);

            final var normB = tmp.getElementAt(0, 0);

            transHomPointA.multiply(q);
            transHomPointA.multiply(homPointB);
            // This is homPointA' * Q * homPointB

            final var angleNumerator = transHomPointA.getElementAt(0, 0);

            final var cosTheta = angleNumerator / Math.sqrt(normA * normB);
            return Math.acos(cosTheta);
        } catch (final WrongSizeException ignore) {
            // This will never happen
            return 0.0;
        }
    }

    /**
     * Checks if two points are perpendicular in the geometry base generated by
     * this quadric.
     *
     * @param pointA    First point.
     * @param pointB    Second point.
     * @param threshold Threshold to determine whether the points are
     *                  perpendicular or not. If the dot product between provided points and this
     *                  quadric is greater than provided threshold, then points won't be assumed
     *                  to be perpendicular. Threshold is provided because of machine precision
     *                  limits, if not provided DEFAULT_PERPENDICULAR_THRESHOLD will be used
     *                  instead.
     * @return True if points are perpendicular, false otherwise.
     * @throws IllegalArgumentException Raised if threshold is negative.
     */
    public boolean arePerpendicularPoints(final Point3D pointA, final Point3D pointB, final double threshold) {
        try {
            // retrieve quadric as matrix
            final var transHomPointA = new Matrix(1, Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH);
            pointA.normalize();
            transHomPointA.setElementAt(0, 0, pointA.getHomX());
            transHomPointA.setElementAt(0, 1, pointA.getHomY());
            transHomPointA.setElementAt(0, 2, pointA.getHomZ());
            transHomPointA.setElementAt(0, 3, pointA.getHomW());

            final var homPointB = new Matrix(Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            pointB.normalize();
            homPointB.setElementAt(0, 0, pointB.getHomX());
            homPointB.setElementAt(1, 0, pointB.getHomY());
            homPointB.setElementAt(2, 0, pointB.getHomZ());
            homPointB.setElementAt(3, 0, pointB.getHomW());

            normalize();
            final var q = asMatrix();
            transHomPointA.multiply(q);
            transHomPointA.multiply(homPointB);
            // This is homPointA' * Q * homPointB

            final var perpend = transHomPointA.getElementAt(0, 0);

            return Math.abs(perpend) < threshold;
        } catch (final WrongSizeException ignore) {
            // This will never happen
            return false;
        }
    }

    /**
     * Checks if two points are perpendicular in the geometry base generated by
     * this quadric.
     *
     * @param pointA First point.
     * @param pointB Second point.
     * @return True if points are perpendicular, false otherwise.
     * @see #arePerpendicularPoints(Point3D, Point3D, double)
     */
    public boolean arePerpendicularPoints(final Point3D pointA, final Point3D pointB) {
        return arePerpendicularPoints(pointA, pointB, DEFAULT_PERPENDICULAR_THRESHOLD);
    }

    /**
     * Sets the values of the dual quadric corresponding to this quadric
     * instance into provided dualQuadric instance.
     * The dual quadric is equal to the inverse of the quadric matrix.
     *
     * @param dualQuadric Dual quadric instance where the values of the dual
     *                    quadric of this quadric instance will be stored.
     * @throws DualQuadricNotAvailableException Raised if the dual quadric does
     *                                          not exist because this quadric instance is degenerate (its inverse
     *                                          cannot be computed).
     */
    public void dualQuadric(final DualQuadric dualQuadric) throws DualQuadricNotAvailableException {
        final var quadricMatrix = asMatrix();
        try {
            final var invMatrix = com.irurueta.algebra.Utils.inverse(quadricMatrix);

            // ensure that resulting matrix after inversion is symmetric
            // by computing the mean of off-diagonal elements
            final var a = invMatrix.getElementAt(0, 0);
            final var b = invMatrix.getElementAt(1, 1);
            final var c = invMatrix.getElementAt(2, 2);
            final var d = 0.5 * (invMatrix.getElementAt(0, 1) + invMatrix.getElementAt(1, 0));
            final var e = 0.5 * (invMatrix.getElementAt(2, 1) + invMatrix.getElementAt(1, 2));
            final var f = 0.5 * (invMatrix.getElementAt(2, 0) + invMatrix.getElementAt(0, 2));
            final var g = 0.5 * (invMatrix.getElementAt(3, 0) + invMatrix.getElementAt(0, 3));
            final var h = 0.5 * (invMatrix.getElementAt(3, 1) + invMatrix.getElementAt(1, 3));
            final var i = 0.5 * (invMatrix.getElementAt(3, 2) + invMatrix.getElementAt(2, 3));
            final var j = invMatrix.getElementAt(3, 3);
            dualQuadric.setParameters(a, b, c, d, e, f, g, h, i, j);
        } catch (final AlgebraException e) {
            throw new DualQuadricNotAvailableException(e);
        }
    }

    /**
     * Computes the dual quadric of this quadric.
     * The dual quadric is equal to the inverse of the quadric matrix
     *
     * @return A new DualQuadric corresponding to the dual quadric of this
     * instance.
     * @throws DualQuadricNotAvailableException Raised if the dual quadric does
     *                                          not exist because this quadric instance is degenerate (its inverse cannot
     *                                          be computed).
     */
    public DualQuadric getDualQuadric() throws DualQuadricNotAvailableException {
        final var dualQuadric = new DualQuadric();
        dualQuadric(dualQuadric);
        return dualQuadric;
    }

    /**
     * Sets parameters of this quadric so that provided points lie within it
     * (are locus).
     *
     * @param point1 1st point.
     * @param point2 2nd point.
     * @param point3 3rd point.
     * @param point4 4th point.
     * @param point5 5th point.
     * @param point6 6th point.
     * @param point7 7th point.
     * @param point8 8th point.
     * @param point9 9th point.
     * @throws CoincidentPointsException Raised if points are coincident or
     *                                   produce a degenerated configuration.
     */
    public final void setParametersFromPoints(
            final Point3D point1, final Point3D point2, final Point3D point3, final Point3D point4,
            final Point3D point5, final Point3D point6, final Point3D point7, final Point3D point8,
            final Point3D point9) throws CoincidentPointsException {

        // normalize points to increase accuracy
        point1.normalize();
        point2.normalize();
        point3.normalize();
        point4.normalize();
        point5.normalize();
        point6.normalize();
        point7.normalize();
        point8.normalize();
        point9.normalize();

        try {
            // each point belonging to a quadric follows equation:
            // p' * Q * p = 0 ==>
            // x^2 + y^2 + z^2 + 2*x*y + 2*x*z + 2*y*z + 2*x*w + 2*y*w +
            // 2*z*w + w^2 = 0

            final var m = new Matrix(9, 10);
            var x = point1.getHomX();
            var y = point1.getHomY();
            var z = point1.getHomZ();
            var w = point1.getHomW();
            m.setElementAt(0, 0, x * x);
            m.setElementAt(0, 1, y * y);
            m.setElementAt(0, 2, z * z);
            m.setElementAt(0, 3, 2.0 * x * y);
            m.setElementAt(0, 4, 2.0 * x * z);
            m.setElementAt(0, 5, 2.0 * y * z);
            m.setElementAt(0, 6, 2.0 * x * w);
            m.setElementAt(0, 7, 2.0 * y * w);
            m.setElementAt(0, 8, 2.0 * z * w);
            m.setElementAt(0, 9, w * w);
            x = point2.getHomX();
            y = point2.getHomY();
            z = point2.getHomZ();
            w = point2.getHomW();
            m.setElementAt(1, 0, x * x);
            m.setElementAt(1, 1, y * y);
            m.setElementAt(1, 2, z * z);
            m.setElementAt(1, 3, 2.0 * x * y);
            m.setElementAt(1, 4, 2.0 * x * z);
            m.setElementAt(1, 5, 2.0 * y * z);
            m.setElementAt(1, 6, 2.0 * x * w);
            m.setElementAt(1, 7, 2.0 * y * w);
            m.setElementAt(1, 8, 2.0 * z * w);
            m.setElementAt(1, 9, w * w);
            x = point3.getHomX();
            y = point3.getHomY();
            z = point3.getHomZ();
            w = point3.getHomW();
            m.setElementAt(2, 0, x * x);
            m.setElementAt(2, 1, y * y);
            m.setElementAt(2, 2, z * z);
            m.setElementAt(2, 3, 2.0 * x * y);
            m.setElementAt(2, 4, 2.0 * x * z);
            m.setElementAt(2, 5, 2.0 * y * z);
            m.setElementAt(2, 6, 2.0 * x * w);
            m.setElementAt(2, 7, 2.0 * y * w);
            m.setElementAt(2, 8, 2.0 * z * w);
            m.setElementAt(2, 9, w * w);
            x = point4.getHomX();
            y = point4.getHomY();
            z = point4.getHomZ();
            w = point4.getHomW();
            m.setElementAt(3, 0, x * x);
            m.setElementAt(3, 1, y * y);
            m.setElementAt(3, 2, z * z);
            m.setElementAt(3, 3, 2.0 * x * y);
            m.setElementAt(3, 4, 2.0 * x * z);
            m.setElementAt(3, 5, 2.0 * y * z);
            m.setElementAt(3, 6, 2.0 * x * w);
            m.setElementAt(3, 7, 2.0 * y * w);
            m.setElementAt(3, 8, 2.0 * z * w);
            m.setElementAt(3, 9, w * w);
            x = point5.getHomX();
            y = point5.getHomY();
            z = point5.getHomZ();
            w = point5.getHomW();
            m.setElementAt(4, 0, x * x);
            m.setElementAt(4, 1, y * y);
            m.setElementAt(4, 2, z * z);
            m.setElementAt(4, 3, 2.0 * x * y);
            m.setElementAt(4, 4, 2.0 * x * z);
            m.setElementAt(4, 5, 2.0 * y * z);
            m.setElementAt(4, 6, 2.0 * x * w);
            m.setElementAt(4, 7, 2.0 * y * w);
            m.setElementAt(4, 8, 2.0 * z * w);
            m.setElementAt(4, 9, w * w);
            x = point6.getHomX();
            y = point6.getHomY();
            z = point6.getHomZ();
            w = point6.getHomW();
            m.setElementAt(5, 0, x * x);
            m.setElementAt(5, 1, y * y);
            m.setElementAt(5, 2, z * z);
            m.setElementAt(5, 3, 2.0 * x * y);
            m.setElementAt(5, 4, 2.0 * x * z);
            m.setElementAt(5, 5, 2.0 * y * z);
            m.setElementAt(5, 6, 2.0 * x * w);
            m.setElementAt(5, 7, 2.0 * y * w);
            m.setElementAt(5, 8, 2.0 * z * w);
            m.setElementAt(5, 9, w * w);
            x = point7.getHomX();
            y = point7.getHomY();
            z = point7.getHomZ();
            w = point7.getHomW();
            m.setElementAt(6, 0, x * x);
            m.setElementAt(6, 1, y * y);
            m.setElementAt(6, 2, z * z);
            m.setElementAt(6, 3, 2.0 * x * y);
            m.setElementAt(6, 4, 2.0 * x * z);
            m.setElementAt(6, 5, 2.0 * y * z);
            m.setElementAt(6, 6, 2.0 * x * w);
            m.setElementAt(6, 7, 2.0 * y * w);
            m.setElementAt(6, 8, 2.0 * z * w);
            m.setElementAt(6, 9, w * w);
            x = point8.getHomX();
            y = point8.getHomY();
            z = point8.getHomZ();
            w = point8.getHomW();
            m.setElementAt(7, 0, x * x);
            m.setElementAt(7, 1, y * y);
            m.setElementAt(7, 2, z * z);
            m.setElementAt(7, 3, 2.0 * x * y);
            m.setElementAt(7, 4, 2.0 * x * z);
            m.setElementAt(7, 5, 2.0 * y * z);
            m.setElementAt(7, 6, 2.0 * x * w);
            m.setElementAt(7, 7, 2.0 * y * w);
            m.setElementAt(7, 8, 2.0 * z * w);
            m.setElementAt(7, 9, w * w);
            x = point9.getHomX();
            y = point9.getHomY();
            z = point9.getHomZ();
            w = point9.getHomW();
            m.setElementAt(8, 0, x * x);
            m.setElementAt(8, 1, y * y);
            m.setElementAt(8, 2, z * z);
            m.setElementAt(8, 3, 2.0 * x * y);
            m.setElementAt(8, 4, 2.0 * x * z);
            m.setElementAt(8, 5, 2.0 * y * z);
            m.setElementAt(8, 6, 2.0 * x * w);
            m.setElementAt(8, 7, 2.0 * y * w);
            m.setElementAt(8, 8, 2.0 * z * w);
            m.setElementAt(8, 9, w * w);

            // normalize each row to increase accuracy
            final var row = new double[10];
            double rowNorm;
            for (var j = 0; j < 9; j++) {
                m.getSubmatrixAsArray(j, 0, j, 9, row);
                rowNorm = com.irurueta.algebra.Utils.normF(row);
                for (var i = 0; i < 10; i++) {
                    m.setElementAt(j, i, m.getElementAt(j, i) / rowNorm);
                }
            }

            final var decomposer = new SingularValueDecomposer(m);
            decomposer.decompose();

            if (decomposer.getRank() < 9) {
                throw new CoincidentPointsException();
            }

            // the right null-space of m contains the parameters a, b, c, d, e ,f
            // of the conic
            final var v = decomposer.getV();

            final var a = v.getElementAt(0, 9);
            final var b = v.getElementAt(1, 9);
            final var c = v.getElementAt(2, 9);
            final var d = v.getElementAt(3, 9);

            final var f = v.getElementAt(4, 9);
            final var e = v.getElementAt(5, 9);

            final var g = v.getElementAt(6, 9);
            final var h = v.getElementAt(7, 9);
            final var i = v.getElementAt(8, 9);
            final var j = v.getElementAt(9, 9);

            setParameters(a, b, c, d, e, f, g, h, i, j);
        } catch (final AlgebraException ex) {
            throw new CoincidentPointsException(ex);
        }
    }

    /**
     * Returns a plane tangent to this quadric at provided point, as long as
     * the provided point is locus of this quadric.
     *
     * @param point point where plane must be tangent to quadric.
     * @return a plane tangent to this quadric.
     * @throws NotLocusException if provided point is not locus of this quadric.
     */
    public Plane getTangentPlaneAt(final Point3D point) throws NotLocusException {
        final var plane = new Plane();
        tangentPlaneAt(point, plane, DEFAULT_LOCUS_THRESHOLD);
        return plane;

    }

    /**
     * Computes a plane tangent to this quadric at provided point, as long as
     * the provided point is locus of this quadric up to provided threshold.
     *
     * @param point     point where plane must be tangent to quadric.
     * @param plane     plane where computed result will be stored.
     * @param threshold threshold to determine if provided point is locus or not
     *                  of this quadric. Usually this is a small value close to zero.
     * @throws NotLocusException        if provided point is not locus of this quadric.
     * @throws IllegalArgumentException if provided threshold is negative.
     */
    public void tangentPlaneAt(final Point3D point, final Plane plane, final double threshold)
            throws NotLocusException {

        if (!isLocus(point, threshold)) {
            throw new NotLocusException();
        }

        point.normalize();
        normalize();

        final var q = asMatrix();

        try {
            final var p = new Matrix(Point3D.POINT3D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            p.setElementAt(0, 0, point.getHomX());
            p.setElementAt(1, 0, point.getHomY());
            p.setElementAt(2, 0, point.getHomZ());
            p.setElementAt(3, 0, point.getHomW());

            q.multiply(p);
        } catch (final WrongSizeException ignore) {
            // never happens
        }

        plane.setParameters(q.getElementAt(0, 0), q.getElementAt(1, 0),
                q.getElementAt(2, 0), q.getElementAt(3, 0));
    }

    /**
     * Intersects this quadric with provided plane.
     * Notice that result of intersection is expressed on original quadric
     * coordinates.
     * If resulting conic needs to be expressed in terms of plane coordinates,
     * then the plane and the conic must be rotated so that the plane becomes
     * an xy-plane.
     *
     * @param plane  plane to intersect this quadric with.
     * @param result instance where resulting intersection will be stored.
     */
    public void intersectWith(final Plane plane, final Conic result) {
        // A plane follows expression: A*x + B*y + C*z + D*w = 0

        // A quadric has the following matrix form:
        // Q =   [A  D   F   G]
        //       [D  B   E   H]
        //       [F  E   C   I]
        //       [G  H   I   J]
        // [x y z w][A D F G][x] = [x y z w][A*x + D*y + F*z + G*w] =
        //          [D B E H][y]            [D*x + B*y + E*z + H*w]
        //          [F E C I][z]            [F*x + E*y + C*z + I*w]
        //          [G H I J][w]            [G*x + H*y + I*z + J*w]
        // = A*x^2 + D*x*y + F*x*z + G*x*w + D*x*y + B*y^2 + E*y*z + H*y*w +
        // F*x*z + E*y*z + C*z^2 + I*z*w + G*x*w + H*y*w + I*z*w + J*w^2 =
        // = A*x^2 + B*y^2 + C*z^2 + 2*D*x*y + 2*E*y*z + 2*F*x*z + 2*G*x*w + 2*H*y*w + 2*I*z*w + J*w^2
        // which follows expression:
        // A*x^2 + B*y^2 + C*z^2 + 2*D*x*y + 2*E*y*z + 2*F*x*z + 2*G*x*w + 2*H*y*w + 2*I*z*w + J*w^2 = 0

        // A conic has the following matrix form:
        // C = [A    B   D]
        //     [B    C   E]
        //     [D    E   F]
        // [x y w][A B D][x] = [x y w][A*x + B*y + D*w] =
        //        [B C E][y]          [B*x + C*y + E*w]
        //        [D E F][w]          [D*x + E*y + F*w]
        // = A*x^2 + B*x*y + D*x*w + B*x*y + C*y^2 + E*y*w + D*x*w + E*y*w + F*w^2 =
        // = A*x^2 + 2*B*x*y + C*y^2 + 2*D*x*w + 2*E*y*w + F*w^2
        // which follows expression:
        // A*x^2 + 2*B*x*y + C*y^2 + 2*D*x*w + 2*E*y*w + F*w^2 = 0

        // Quadric parameters
        final var aQ = getA();
        final var bQ = getB();
        final var cQ = getC();
        final var dQ = getD();
        final var eQ = getE();
        final var fQ = getF();
        final var gQ = getG();
        final var hQ = getH();
        final var iQ = getI();
        final var jQ = getJ();

        // Plane parameters
        final var aP = plane.getA();
        final var bP = plane.getB();
        final var cP = plane.getC();
        final var dP = plane.getD();

        // we solve the following system of equations:
        // aQ*x^2 + bQ*y^2 + cQ*z^2 + 2*dQ*x*y + 2*eQ*y*z + 2*fQ*x*z + 2*gQ*x*w + 2*hQ*y*w + 2*iQ*z*w + jQ*w^2 = 0
        // aP*x + bP*y + cP*z + dP*w = 0

        // Isolating z in plane equation:
        // z = (- aP*x - bP*y - dP*w)/cP

        // and substituting in quadric equation:
        // aQ*x^2 + bQ*y^2 + cQ*(- aP*x - bP*y - dP*w)^2/cP^2 + 2*dQ*x*y +
        // 2*eQ*y*(- aP*x - bP*y - dP*w)/cP + 2*fQ*x*(- aP*x - bP*y - dP*w)/cP +
        // 2*gQ*x*w + 2*hQ*y*w + 2*iQ*(- aP*x - bP*y - dP*w)/cP*w + jQ*w^2 = 0

        // aQ*x^2 + bQ*y^2 + cQ*(- aP*x - bP*y - dP*w)^2/cP^2 + 2*dQ*x*y +
        // -2*eQ*aP/cP*x*y -2*eQ*bP/cP*y^2 -2*eQ*dP/cP*y*w +
        // -2*fQ*aP/cP*x^2 -2*fQ*bP/cP*x*y -2*fQ*dP/cP*x*w +
        // 2*gQ*x*w + 2*hQ*y*w +
        // -2*iQ*aP/cP*x*w -2*iQ*bP/cP*y*w -2*iQ*dP/cP*w^2 +
        // jQ*w^2 = 0

        // aQ*x^2 + bQ*y^2 +
        // aP^2*cQ/cP^2*x^2 + 2*aP*bP*cQ/cP^2*x*y + 2*aP*cQ*dP/cP^2*x*w +
        // bP^2*cQ/cP^2*y^2 + 2*bP*cQ*dP/cP^2*y*w + cQ*dP^2/cP^2*w^2 +
        // 2*dQ*x*y +
        // -2*eQ*aP/cP*x*y -2*eQ*bP/cP*y^2 -2*eQ*dP/cP*y*w +
        // -2*fQ*aP/cP*x^2 -2*fQ*bP/cP*x*y -2*fQ*dP/cP*x*w +
        // 2*gQ*x*w + 2*hQ*y*w +
        // -2*iQ*aP/cP*x*w -2*iQ*bP/cP*y*w -2*iQ*dP/cP*w^2 +
        // jQ*w^2 = 0

        // (aQ + aP^2*cQ/cP^2 -2*fQ*aP/cP)*x^2 +
        // (2*aP*bP*cQ/cP^2 + 2*dQ -2*eQ*aP/cP -2*fQ*bP/cP)*x*y +
        // (bQ + bP^2*cQ/cP^2 -2*eQ*bP/cP)*y^2 +
        // (2*aP*cQ*dP/cP^2 -2*fQ*dP/cP + 2*gQ -2*iQ*aP/cP)*x*w +
        // (2*bP*cQ*dP/cP^2 -2*eQ*dP/cP + 2*hQ -2*iQ*bP/cP)*y*w +
        // (cQ*dP^2/cP^2 -2*iQ*dP/cP + jQ)*w^2 = 0


        // (aQ - 2*aP*fQ/cP + cQ*aP^2/cP^2)*x^2 +
        // 2*(dQ - bP*fQ/cP - eQ*aP/cP + aP*bP*cQ/cP^2)*x*y +
        // 2*(gQ - dP*fQ/cP - aP*iQ/cP + cQ*aP*dP/cP^2)*x*w +
        // (bQ - 2*bP*eQ/cP + cQ*bP^2/cP^2)*y^2 +
        // 2*(hQ - bP*iQ/cP - eQ*dP/cP + cQ*bP*dP/cP^2)*y*w +
        // (jQ - 2*dP*iQ/cP + cQ*dP^2/cP^2)*w^2 = 0


        // Comparing with conic equation:
        // aC*x^2 + 2*bC*x*y + 2*dC*x*w + cC*y^2 + 2*eC*y*w + fC*w^2 = 0

        // then conic parameters become:
        // aC = aQ - 2*aP*fQ/cP + cQ*aP^2/cP^2
        // bC = dQ - bP*fQ/cP - eQ*aP/cP + aP*bP*cQ/cP^2
        // cC = bQ - 2*bP*eQ/cP + cQ*bP^2/cP^2
        // dC = gQ - dP*fQ/cP - aP*iQ/cP + cQ*aP*dP/cP^2
        // eC = hQ - bP*iQ/cP - eQ*dP/cP + cQ*bP*dP/cP^2
        // fC = jQ - 2*dP*iQ/cP + cQ*dP^2/cP^2

        final var aP2 = aP * aP;
        final var bP2 = bP * bP;
        final var cP2 = cP * cP;
        final var dP2 = dP * dP;

        final var aC = aQ - 2.0 * aP * fQ / cP + cQ * aP2 / cP2;
        final var bC = dQ - bP * fQ / cP - eQ * aP / cP + aP * bP * cQ / cP2;
        final var cC = bQ - 2.0 * bP * eQ / cP + cQ * bP2 / cP2;
        final var dC = gQ - dP * fQ / cP - aP * iQ / cP + cQ * aP * dP / cP2;
        final var eC = hQ - bP * iQ / cP - eQ * dP / cP + cQ * bP * dP / cP2;
        final var fC = jQ - 2.0 * dP * iQ / cP + cQ * dP2 / cP2;

        result.setParameters(aC, bC, cC, dC, eC, fC);
    }

    /**
     * Intersects this quadric with provided plane.
     *
     * @param plane plane to intersect this quadric with.
     * @return conic resulting from the intersection.
     */
    public Conic intersectWith(final Plane plane) {
        final var result = new Conic();
        intersectWith(plane, result);
        return result;
    }

    /**
     * Gets the point of this quadric that is closest to provided point, using
     * {@link #DEFAULT_LOCUS_THRESHOLD} as threshold to detect degenerate
     * quadrics.
     * <p>
     * See {@link #closestPoint(Point3D, Point3D, double)} for details about the
     * algorithm and its references. Provided point is not modified.
     *
     * @param point point whose closest point on this quadric is wanted. It must
     *              be a finite point (i.e. not at infinity).
     * @return a new point containing the closest point of this quadric.
     * @throws DegenerateQuadricException if this quadric is degenerate or has no
     *                                    real points.
     * @throws IllegalArgumentException   if provided point is not finite.
     */
    public Point3D getClosestPoint(final Point3D point) throws DegenerateQuadricException {
        return getClosestPoint(point, DEFAULT_LOCUS_THRESHOLD);
    }

    /**
     * Gets the point of this quadric that is closest to provided point.
     * <p>
     * See {@link #closestPoint(Point3D, Point3D, double)} for details about the
     * algorithm and its references. Provided point is not modified.
     *
     * @param point     point whose closest point on this quadric is wanted. It
     *                  must be a finite point (i.e. not at infinity).
     * @param threshold relative threshold used to detect degenerate quadrics.
     * @return a new point containing the closest point of this quadric.
     * @throws DegenerateQuadricException if this quadric is degenerate or has no
     *                                    real points.
     * @throws IllegalArgumentException   if provided threshold is negative or
     *                                    provided point is not finite.
     */
    public Point3D getClosestPoint(final Point3D point, final double threshold) throws DegenerateQuadricException {
        final var result = Point3D.create();
        closestPoint(point, result, threshold);
        return result;
    }

    /**
     * Computes the point of this quadric that is closest to provided point.
     * <p>
     * The quadric is expressed as {@code x'Ax + 2g'x + j = 0}, where
     * {@code A = [[a, d, f], [d, b, e], [f, e, c]]} is the upper-left 3x3 block
     * of the quadric matrix, {@code g = (g, h, i)}, {@code j} is the last
     * element of the quadric matrix and {@code x} are inhomogeneous
     * coordinates. The closest point {@code x} to a point {@code p} is a
     * stationary point of {@code |x - p|^2} subject to the quadric constraint,
     * so the Lagrange multiplier method gives
     * {@code (I + lambda * A) x = p - lambda * g} (i.e. the vector from the
     * closest point to the query point is normal to the quadric).
     * <p>
     * Diagonalizing {@code A = R diag(m1, m2, m3) R'} (Jacobi eigenvalue
     * algorithm for symmetric matrices) and expressing {@code p} and {@code g}
     * in the rotated frame ({@code q = R'p}, {@code h = R'g}) gives
     * {@code u_i = (q_i - lambda * h_i) / (1 + lambda * m_i)}, and replacing
     * those values into the quadric equation
     * {@code sum_i(m_i u_i^2 + 2 h_i u_i) + j = 0} yields, after multiplying by
     * {@code prod_i (1 + lambda * m_i)^2}, the polynomial
     * {@code sum_i [m_i (q_i - lambda h_i)^2 + 2 h_i (q_i - lambda h_i)
     * (1 + lambda m_i)] prod_{k != i} (1 + lambda m_k)^2
     * + j prod_i (1 + lambda m_i)^2 = 0} of degree at most 6 in
     * {@code lambda}. Its real roots (found with
     * {@link LaguerrePolynomialRootsEstimator}, or by real-root isolation and
     * {@link BrentSingleRootEstimator} if Laguerre's method fails to converge,
     * and polished with Newton steps that are only accepted when they reduce
     * the value of the polynomial) give the candidate points.
     * <p>
     * Principal axes along which the query point has a vanishing component
     * (e.g. a query point on a principal plane or axis of an ellipsoid, or the
     * center of a sphere) are excluded from the polynomial, and the "hard case"
     * where {@code lambda = -1 / m_i} (so that the component along such axis is
     * not determined by the stationarity condition) is solved separately.
     * Repeated eigenvalues (spheres, spheroids and other quadrics of
     * revolution) are handled by choosing, within the eigenspace of the
     * repeated eigenvalue, an axis aligned with the query point, so that the
     * remaining axes of such eigenspace become hard-case axes. If the query
     * point is the center of a sphere, any point of the sphere is equally close
     * and the one along the positive x axis from the center is returned.
     * <p>
     * When the query point is close to (but not on) a principal plane, the
     * polynomial has nearly repeated roots that cannot be accurately estimated,
     * so every candidate (including approximate hard-case candidates) is
     * refined with Newton's method on the Lagrange system
     * {@code (I + lambda * A) x = p - lambda * g}, {@code x'Ax + 2g'x + j = 0}.
     * Refinements that do not converge, and candidates not lying on the
     * quadric, are discarded, and the candidate
     * nearest to {@code p} is returned after a few Newton steps projecting it
     * onto the quadric.
     * Ellipsoids, spheres, paraboloids, hyperboloids of one and two sheets and
     * elliptic, hyperbolic and parabolic cylinders are handled uniformly.
     * <p>
     * To make results and tolerances independent of the size, position and
     * scale of the quadric, the computation is done in a canonical frame whose
     * origin is the center of the quadric (central quadrics and cylinders) or
     * its vertex (paraboloids and parabolic cylinders), whose axes are the
     * principal axes of the quadric, and whose unit length is a characteristic
     * length of the quadric (largest semi-axis or focal parameter).
     * <p>
     * References:
     * <ul>
     * <li>D. Eberly. "Distance from a Point to an Ellipse, an Ellipsoid, or a
     * Hyperellipsoid". Geometric Tools, 2013 (last modified 2020).
     * <a href="https://www.geometrictools.com/Documentation/DistancePointEllipseEllipsoid.pdf">
     * https://www.geometrictools.com/Documentation/DistancePointEllipseEllipsoid.pdf</a>
     * (normal of the closest point directed towards the query point,
     * stationarity condition in terms of a scalar multiplier, conversion to a
     * polynomial of degree 6, reduction of spheres and spheroids, and hard
     * cases of query points with vanishing components along the principal
     * axes).</li>
     * <li>"Quadric". Wikipedia.
     * <a href="https://en.wikipedia.org/wiki/Quadric">
     * https://en.wikipedia.org/wiki/Quadric</a> (matrix form of a quadric and
     * classification of quadrics and degenerate quadrics).</li>
     * </ul>
     * Provided point is not modified.
     *
     * @param point     point whose closest point on this quadric is wanted. It
     *                  must be a finite point (i.e. not at infinity).
     * @param result    instance where the closest point will be stored.
     * @param threshold relative threshold used to detect degenerate quadrics (the
     *                  value of the quadric equation at its center, or the
     *                  linear term along the axis of a paraboloid, must be larger
     *                  than this fraction of the terms it is computed from).
     *                  Values below 1e-13 (including zero) are raised to 1e-13,
     *                  since those tests are always affected by rounding
     *                  errors. Repeated eigenvalues (quadrics of revolution) are
     *                  detected with an internal tolerance that does not depend
     *                  on this threshold.
     * @throws DegenerateQuadricException if this quadric is degenerate (such as a
     *                                    cone, a single point, a line, a plane or
     *                                    a pair of planes), has no real points
     *                                    (such as an imaginary ellipsoid), or the
     *                                    numerical computation fails.
     * @throws IllegalArgumentException   if provided threshold is negative or
     *                                    provided point is not finite.
     */
    public void closestPoint(final Point3D point, final Point3D result, final double threshold)
            throws DegenerateQuadricException {
        if (threshold < MIN_THRESHOLD) {
            throw new IllegalArgumentException();
        }

        final var p = new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
        if (!Arrays.stream(p).allMatch(Double::isFinite)) {
            throw new IllegalArgumentException();
        }

        final double[] x;
        try {
            x = computeClosestPoint(p, threshold);
        } catch (final RuntimeException ex) {
            throw new DegenerateQuadricException(ex);
        }
        result.setInhomogeneousCoordinates(x[0], x[1], x[2]);
    }

    /**
     * Gets the shortest (euclidean) distance from provided point to this
     * quadric, using {@link #DEFAULT_LOCUS_THRESHOLD} as threshold to detect
     * degenerate quadrics.
     * <p>
     * See {@link #closestPoint(Point3D, Point3D, double)} for details about the
     * algorithm and its references. Provided point is not modified.
     *
     * @param point point to compute the distance from. It must be a finite
     *              point (i.e. not at infinity).
     * @return shortest distance to this quadric (non-negative).
     * @throws DegenerateQuadricException if this quadric is degenerate or has no
     *                                    real points.
     * @throws IllegalArgumentException   if provided point is not finite.
     */
    public double getShortestDistance(final Point3D point) throws DegenerateQuadricException {
        return getShortestDistance(point, DEFAULT_LOCUS_THRESHOLD);
    }

    /**
     * Gets the shortest (euclidean) distance from provided point to this
     * quadric.
     * <p>
     * See {@link #closestPoint(Point3D, Point3D, double)} for details about the
     * algorithm and its references. Provided point is not modified.
     *
     * @param point     point to compute the distance from. It must be a finite
     *                  point (i.e. not at infinity).
     * @param threshold relative threshold used to detect degenerate quadrics.
     * @return shortest distance to this quadric (non-negative).
     * @throws DegenerateQuadricException if this quadric is degenerate or has no
     *                                    real points.
     * @throws IllegalArgumentException   if provided threshold is negative or
     *                                    provided point is not finite.
     */
    public double getShortestDistance(final Point3D point, final double threshold)
            throws DegenerateQuadricException {
        final var closest = getClosestPoint(point, threshold);
        return point.distanceTo(closest);
    }

    /**
     * Computes inhomogeneous coordinates of the point of this quadric closest
     * to provided inhomogeneous coordinates.
     * <p>
     * To make the computation independent of the size, position and scale of
     * the quadric, coordinates are first expressed in a canonical frame (see
     * {@link #computeCanonicalForm(double[], double[], double, double)}).
     *
     * @param p         inhomogeneous coordinates of the query point.
     * @param threshold relative threshold to detect degenerate quadrics.
     * @return array containing inhomogeneous coordinates of the closest point.
     * @throws DegenerateQuadricException if this quadric is degenerate or has no
     *                                    real points.
     */
    private double[] computeClosestPoint(final double[] p, final double threshold)
            throws DegenerateQuadricException {
        final var a = getA();
        final var b = getB();
        final var c = getC();
        final var d = getD();
        final var e = getE();
        final var f = getF();
        final var g = getG();
        final var h = getH();
        final var i = getI();
        final var j = getJ();

        // normalize parameters so that the quadric matrix has unit Frobenius norm
        final var norm = Math.sqrt(a * a + b * b + c * c + j * j
                + 2.0 * (d * d + e * e + f * f + g * g + h * h + i * i));
        if (norm == 0.0 || !Double.isFinite(norm)) {
            throw new DegenerateQuadricException();
        }

        final var quadratic = createSquareMatrix(DIMENSIONS,
                a / norm, d / norm, f / norm,
                d / norm, b / norm, e / norm,
                f / norm, e / norm, c / norm);
        final var linear = new double[]{g / norm, h / norm, i / norm};
        final var constant = j / norm;

        // A = R diag(m) R', where columns of R are the eigenvectors of A
        final var rotation = createSquareMatrix(DIMENSIONS);
        final var eigenvalues = symmetricEigenDecomposition(quadratic, rotation);
        final var rotatedLinear = rotateToPrincipalAxes(rotation, linear);
        final var rotatedPoint = rotateToPrincipalAxes(rotation, p);

        final var canonical = computeCanonicalForm(eigenvalues, rotatedLinear, constant, threshold);
        final var length = canonical[CANONICAL_LENGTH_POS];

        // quadric and query point expressed in canonical coordinates v such that u = origin + length * v
        final var query = new double[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            query[k] = (rotatedPoint[k] - canonical[k]) / length;
        }
        final var canonicalEigenvalues = Arrays.copyOfRange(canonical, CANONICAL_EIGENVALUES_POS,
                CANONICAL_EIGENVALUES_POS + DIMENSIONS);
        final var canonicalLinear = Arrays.copyOfRange(canonical, CANONICAL_LINEAR_POS,
                CANONICAL_LINEAR_POS + DIMENSIONS);

        final var v = computeClosestPointInCanonicalForm(canonicalEigenvalues, canonicalLinear,
                canonical[CANONICAL_CONSTANT_POS], query, rotation);

        final var u = new double[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            u[k] = canonical[k] + length * v[k];
        }
        return rotateFromPrincipalAxes(rotation, u);
    }

    /**
     * Computes the canonical form of a quadric expressed in its principal axes
     * as {@code sum_i(m_i u_i^2 + 2 h_i u_i) + j = 0}, and checks that the
     * quadric is not degenerate and has real points.
     * <p>
     * For central quadrics (ellipsoids and hyperboloids) and cylinders whose
     * axis has no linear term, the origin of the canonical frame is the center
     * (or a point of the axis) of the quadric and its unit length the largest
     * semi-axis. For paraboloids and parabolic cylinders the origin is the
     * vertex and the unit length the focal parameter. Degeneracy is detected
     * with relative tests (cancellation of the terms evaluating the quadric at
     * its center, or vanishing linear term along the null space of the
     * quadratic part), so that it does not depend on the size or position of
     * the quadric.
     *
     * @param eigenvalues eigenvalues of the normalized quadratic part.
     * @param linear      normalized linear term expressed in the principal axes.
     * @param constant    normalized constant term.
     * @param threshold   relative threshold to detect degenerate quadrics.
     * @return array containing the origin of the canonical frame (3 values,
     * expressed in principal axes), the unit length of the canonical frame,
     * the eigenvalues (3 values), the linear term (3 values) and the constant
     * term of the quadric in the canonical frame.
     * @throws DegenerateQuadricException if quadric is degenerate or has no real
     *                                    points.
     */
    private static double[] computeCanonicalForm(
            final double[] eigenvalues, final double[] linear, final double constant, final double threshold)
            throws DegenerateQuadricException {
        // tests below are always affected by rounding errors, so the threshold has a lower bound
        final var effectiveThreshold = Math.max(threshold, MIN_DEGENERACY_THRESHOLD);
        var maxEigenvalue = 0.0;
        for (final var eigenvalue : eigenvalues) {
            maxEigenvalue = Math.max(maxEigenvalue, Math.abs(eigenvalue));
        }
        if (maxEigenvalue == 0.0) {
            // no quadratic terms: a plane or no points at all
            throw new DegenerateQuadricException();
        }

        final var isNull = new boolean[DIMENSIONS];
        var nullCount = 0;
        var nullLinear2 = 0.0;
        var linear2 = 0.0;
        var minEigenvalue = Double.POSITIVE_INFINITY;
        var inverseSum = 0.0;
        final var origin = new double[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            linear2 += linear[k] * linear[k];
            isNull[k] = Math.abs(eigenvalues[k]) <= NULL_EIGENVALUE_THRESHOLD * maxEigenvalue;
            if (isNull[k]) {
                nullCount++;
                nullLinear2 += linear[k] * linear[k];
            } else {
                minEigenvalue = Math.min(minEigenvalue, Math.abs(eigenvalues[k]));
                origin[k] = -linear[k] / eigenvalues[k];
                inverseSum += linear[k] * linear[k] / eigenvalues[k];
            }
        }

        final var nullLinear = Math.sqrt(nullLinear2);
        final var parabolic = nullCount > 0 && nullLinear > effectiveThreshold * Math.sqrt(linear2);

        final double length;
        final double canonicalConstant;
        if (parabolic) {
            // paraboloid or parabolic cylinder: origin at vertex
            final var s = (inverseSum - constant) / (2.0 * nullLinear);
            for (var k = 0; k < DIMENSIONS; k++) {
                if (isNull[k]) {
                    origin[k] = s * linear[k] / nullLinear;
                }
            }
            length = nullLinear / maxEigenvalue;
            canonicalConstant = 0.0;
        } else {
            // central quadric or cylinder: origin at center
            final var gt = -inverseSum;
            final var k = constant + gt;
            if (Math.abs(k) <= effectiveThreshold * Math.max(Math.abs(constant), Math.abs(gt))) {
                // a cone, a pair of intersecting planes, a line, a point or a double plane
                throw new DegenerateQuadricException();
            }
            if (nullCount > 1) {
                // a pair of parallel planes or no points at all
                throw new DegenerateQuadricException();
            }
            var imaginary = true;
            for (var i = 0; i < DIMENSIONS; i++) {
                if (!isNull[i] && eigenvalues[i] * k < 0.0) {
                    imaginary = false;
                }
            }
            if (imaginary) {
                // imaginary ellipsoid or imaginary elliptic cylinder
                throw new DegenerateQuadricException();
            }
            length = Math.sqrt(Math.abs(k) / minEigenvalue);
            canonicalConstant = k;
        }

        if (!Double.isFinite(length) || length == 0.0 || !Arrays.stream(origin).allMatch(Double::isFinite)) {
            throw new DegenerateQuadricException();
        }

        final var result = new double[CANONICAL_LENGTH];
        System.arraycopy(origin, 0, result, 0, DIMENSIONS);
        result[CANONICAL_LENGTH_POS] = length;
        final var length2 = length * length;
        for (var k = 0; k < DIMENSIONS; k++) {
            result[CANONICAL_EIGENVALUES_POS + k] = isNull[k] ? 0.0 : eigenvalues[k] * length2;
            result[CANONICAL_LINEAR_POS + k] = parabolic && isNull[k] ? length * linear[k] : 0.0;
        }
        result[CANONICAL_CONSTANT_POS] = canonicalConstant;
        return result;
    }

    /**
     * Computes the point of a quadric closest to provided query point, both
     * expressed in the canonical frame of the quadric (see
     * {@link #computeCanonicalForm(double[], double[], double, double)}), where
     * the quadric is {@code sum_i(m_i v_i^2 + 2 h_i v_i) + f = 0}, has
     * approximately unit size and is centered at the origin.
     *
     * @param eigenvalues eigenvalues m of the quadric in the canonical frame.
     * @param linear      linear term h of the quadric in the canonical frame.
     * @param constant    constant term f of the quadric in the canonical frame.
     * @param query       query point in the canonical frame.
     * @param rotation    matrix whose columns are the principal axes of the
     *                    quadric expressed in the original frame (i.e. its rows
     *                    are the axes of the original frame expressed in the
     *                    principal axes).
     * @return closest point in the canonical frame.
     * @throws DegenerateQuadricException if no candidate point can be found.
     */
    private static double[] computeClosestPointInCanonicalForm(
            final double[] eigenvalues, final double[] linear, final double constant, final double[] query,
            final Matrix rotation) throws DegenerateQuadricException {
        var norm2 = constant * constant;
        for (var k = 0; k < DIMENSIONS; k++) {
            norm2 += eigenvalues[k] * eigenvalues[k] + linear[k] * linear[k];
        }
        final var norm = Math.sqrt(norm2);
        if (norm == 0.0 || !Double.isFinite(norm)) {
            throw new DegenerateQuadricException();
        }
        final var m = new double[DIMENSIONS];
        final var h = new double[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            m[k] = eigenvalues[k] / norm;
            h[k] = linear[k] / norm;
        }
        final var f = constant / norm;

        // principal axes adapted to the query point when there are repeated eigenvalues
        final var axes = new double[DIMENSIONS][DIMENSIONS];
        final var axisEigenvalues = buildPrincipalAxes(m, h, query, rotation, axes);
        final var axisLinear = new double[DIMENSIONS];
        final var axisQuery = new double[DIMENSIONS];
        var queryNorm2 = 0.0;
        for (var k = 0; k < DIMENSIONS; k++) {
            axisLinear[k] = dot(axes[k], h);
            axisQuery[k] = dot(axes[k], query);
            queryNorm2 += query[k] * query[k];
        }

        // axes along which the query point has a vanishing component are excluded from the polynomial
        final var scale = Math.max(1.0, Math.sqrt(queryNorm2));
        final var active = new boolean[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            active[k] = axisEigenvalues[k] == 0.0 || axisLinear[k] != 0.0
                    || Math.abs(axisQuery[k]) > HARD_CASE_THRESHOLD * scale;
            if (!active[k]) {
                // vanishing components are set to zero, so that ties among hard case candidates are exact
                axisQuery[k] = 0.0;
            }
        }

        final var best = new double[]{Double.NaN, Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};
        addCandidatesFromPolynomialRoots(axisEigenvalues, axisLinear, f, axisQuery, active, best);
        addHardCaseCandidates(axisEigenvalues, axisLinear, f, axisQuery, active, best);

        if (Double.isNaN(best[0])) {
            throw new DegenerateQuadricException();
        }

        // refine the result by projecting it onto the quadric (Newton steps)
        final var v = Arrays.copyOf(best, DIMENSIONS);
        final var gradient = new double[DIMENSIONS];
        for (var iter = 0; iter < POLISH_ITERATIONS; iter++) {
            final var value = evaluateCanonical(axisEigenvalues, axisLinear, f, v);
            var gradient2 = 0.0;
            for (var k = 0; k < DIMENSIONS; k++) {
                gradient[k] = 2.0 * (axisEigenvalues[k] * v[k] + axisLinear[k]);
                gradient2 += gradient[k] * gradient[k];
            }
            if (gradient2 == 0.0) {
                break;
            }
            for (var k = 0; k < DIMENSIONS; k++) {
                v[k] -= value * gradient[k] / gradient2;
            }
        }

        // express result in the principal axes of the canonical frame
        final var result = new double[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            for (var r = 0; r < DIMENSIONS; r++) {
                result[r] += v[k] * axes[k][r];
            }
        }
        return result;
    }

    /**
     * Builds an orthonormal set of principal axes of a quadric expressed in
     * canonical form. When the quadric has repeated eigenvalues (quadrics of
     * revolution and spheres) the principal axes are not unique, and the first
     * axis of each eigenspace of a repeated eigenvalue is chosen aligned with
     * the component of the query point in such eigenspace, so that the query
     * point has vanishing components along the remaining axes of such
     * eigenspace. When all eigenvalues are equal (sphere) and the query point
     * is the center, the axes of the original frame are used, so that the
     * closest point along the positive x axis from the center is returned.
     *
     * @param m         eigenvalues of the quadric in the canonical frame.
     * @param h         linear term of the quadric in the canonical frame.
     * @param query     query point in the canonical frame.
     * @param rotation matrix whose rows are the axes of the original frame
     *                 expressed in the principal axes.
     * @param axes     array where the principal axes will be stored (one axis
     *                 per row, expressed in the canonical frame).
     * @return eigenvalue associated to each principal axis.
     */
    private static double[] buildPrincipalAxes(
            final double[] m, final double[] h, final double[] query, final Matrix rotation,
            final double[][] axes) {
        final var labels = new int[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            labels[k] = k;
            Arrays.fill(axes[k], 0.0);
            axes[k][k] = 1.0;
        }
        // repeated eigenvalues are grouped (merging whole groups, so that grouping is transitive)
        for (var k = 0; k < DIMENSIONS; k++) {
            for (var l = k + 1; l < DIMENSIONS; l++) {
                if (m[k] != 0.0 && m[l] != 0.0 && h[k] == 0.0 && h[l] == 0.0
                        && Math.abs(m[k] - m[l])
                        <= REPEATED_EIGENVALUE_THRESHOLD * Math.max(Math.abs(m[k]), Math.abs(m[l]))) {
                    final var oldLabel = labels[l];
                    final var newLabel = labels[k];
                    for (var n = 0; n < DIMENSIONS; n++) {
                        if (labels[n] == oldLabel) {
                            labels[n] = newLabel;
                        }
                    }
                }
            }
        }

        final var result = m.clone();
        for (var label = 0; label < DIMENSIONS; label++) {
            final var members = new int[DIMENSIONS];
            var count = 0;
            var sum = 0.0;
            var r2 = 0.0;
            for (var k = 0; k < DIMENSIONS; k++) {
                if (labels[k] == label) {
                    members[count] = k;
                    count++;
                    sum += m[k];
                    r2 += query[k] * query[k];
                }
            }
            if (count < 2) {
                continue;
            }

            final var mean = sum / count;
            for (var n = 0; n < count; n++) {
                result[members[n]] = mean;
            }

            final var r = Math.sqrt(r2);
            if (r <= HARD_CASE_THRESHOLD * Math.max(1.0, Math.sqrt(dot(query, query)))) {
                if (count == DIMENSIONS) {
                    // sphere center: use the axes of the original frame
                    for (var k = 0; k < DIMENSIONS; k++) {
                        axes[k] = rotation.getSubmatrixAsArray(k, 0, k, DIMENSIONS - 1);
                    }
                }
                continue;
            }
            final var direction = new double[DIMENSIONS];
            for (var n = 0; n < count; n++) {
                direction[members[n]] = query[members[n]] / r;
            }
            if (count == 2) {
                final var first = members[0];
                final var second = members[1];
                axes[first] = direction;
                final var perpendicular = new double[DIMENSIONS];
                perpendicular[first] = -direction[second];
                perpendicular[second] = direction[first];
                axes[second] = perpendicular;
            } else {
                // the three eigenvalues are equal (sphere)
                var minIndex = 0;
                for (var k = 1; k < DIMENSIONS; k++) {
                    if (Math.abs(direction[k]) < Math.abs(direction[minIndex])) {
                        minIndex = k;
                    }
                }
                final var unit = new double[DIMENSIONS];
                unit[minIndex] = 1.0;
                final var perpendicular1 = cross(direction, unit);
                final var perpendicularNorm = Math.sqrt(dot(perpendicular1, perpendicular1));
                for (var k = 0; k < DIMENSIONS; k++) {
                    perpendicular1[k] /= perpendicularNorm;
                }
                axes[0] = direction;
                axes[1] = perpendicular1;
                axes[2] = cross(direction, perpendicular1);
            }
        }
        return result;
    }

    /**
     * Finds real roots of the polynomial in lambda and adds the resulting
     * candidates to the best result found so far.
     *
     * @param m      eigenvalue associated to each principal axis.
     * @param h      linear term along each principal axis.
     * @param f      constant term.
     * @param w      query point along each principal axis.
     * @param active indicates the axes included in the polynomial.
     * @param best   array containing the coordinates and squared distance of
     *               the best candidate so far.
     */
    private static void addCandidatesFromPolynomialRoots(
            final double[] m, final double[] h, final double f, final double[] w, final boolean[] active,
            final double[] best) {
        final var poly = buildLambdaPolynomial(m, h, f, w, active).getPolyParams();
        var maxCoeff = 0.0;
        for (final var coeff : poly) {
            maxCoeff = Math.max(maxCoeff, Math.abs(coeff));
        }
        var length = poly.length;
        while (length > 1 && Math.abs(poly[length - 1]) <= POLYNOMIAL_TRIM_THRESHOLD * maxCoeff) {
            length--;
        }
        if (length < 2) {
            return;
        }

        // Polynomial#trim and Polynomial#getDegree are not used, since they discard coefficients below an absolute
        // threshold (1e-10), which removes legitimate leading coefficients of elongated quadrics
        final var trimmed = new Polynomial(Arrays.copyOf(poly, length));
        for (final var root : estimateRealRoots(trimmed.getPolyParams())) {
            final var lambda = polishRoot(trimmed, root);
            final var v = computeStationaryPoint(lambda, m, h, w, active);
            if (v != null) {
                // stationary by construction, so it may be accepted even if it cannot be refined
                addCandidate(v, lambda, m, h, f, w, best, true);
            }
        }
    }

    /**
     * Polishes a root of a polynomial with a few Newton steps. Each step is
     * only accepted if it reduces the absolute value of the polynomial, so that
     * a step taken where the derivative nearly vanishes (nearly repeated roots)
     * never moves the root far away from its initial estimate.
     *
     * @param poly polynomial.
     * @param root initial estimate of the root.
     * @return polished root.
     */
    private static double polishRoot(final Polynomial poly, final double root) {
        var lambda = root;
        var value = Math.abs(poly.evaluate(lambda));
        for (var i = 0; i < POLISH_ITERATIONS && value > 0.0; i++) {
            final var derivative = poly.evaluateDerivative(lambda);
            if (derivative == 0.0) {
                break;
            }
            final var next = lambda - poly.evaluate(lambda) / derivative;
            final var nextValue = Math.abs(poly.evaluate(next));
            if (Double.isNaN(nextValue) || nextValue >= value) {
                break;
            }
            lambda = next;
            value = nextValue;
        }
        return lambda;
    }

    /**
     * Estimates the real roots of a polynomial (ascending order of powers)
     * using {@link LaguerrePolynomialRootsEstimator}.
     * <p>
     * Laguerre's method may occasionally fail to converge. When that happens,
     * roots are estimated again from the reversed polynomial (whose roots are
     * the inverses of the original roots) and, if that also fails, from the
     * polynomial with a shifted variable. If every attempt fails, real roots
     * are found by isolation and bracketing (see
     * {@link #isolateRealRoots(Polynomial)}), so that a failure of Laguerre's
     * method never prevents the closest point of a valid quadric from being
     * found.
     *
     * @param poly polynomial coefficients (ascending powers). Its leading
     *             coefficient must be non-zero.
     * @return estimated real roots (not polished).
     */
    private static double[] estimateRealRoots(final double[] poly) {
        // roots at zero are factored out
        var zeros = 0;
        while (zeros < poly.length - 1 && poly[zeros] == 0.0) {
            zeros++;
        }
        final var reduced = Arrays.copyOfRange(poly, zeros, poly.length);
        final var result = new double[poly.length - 1];
        if (reduced.length < 2) {
            return result;
        }

        final var roots = estimateComplexRootsWithRetries(reduced);
        if (roots == null) {
            // fallback: every attempt of Laguerre's method failed
            final var isolated = isolateRealRoots(new Polynomial(reduced));
            final var all = new double[zeros + isolated.length];
            System.arraycopy(isolated, 0, all, zeros, isolated.length);
            return all;
        }

        var count = zeros;
        for (final var root : roots) {
            final var re = root.getReal();
            if (Double.isFinite(re)
                    && Math.abs(root.getImaginary()) <= IMAGINARY_ROOT_THRESHOLD * Math.max(1.0, Math.abs(re))) {
                result[count] = re;
                count++;
            }
        }
        return Arrays.copyOf(result, count);
    }

    /**
     * Estimates the complex roots of a polynomial (ascending order of powers)
     * with no roots at zero using {@link LaguerrePolynomialRootsEstimator},
     * retrying with the reversed polynomial and with a shifted variable when
     * Laguerre's method fails.
     *
     * @param poly polynomial coefficients (ascending powers). Its leading and
     *             constant coefficients must be non-zero.
     * @return estimated roots, or null if every attempt failed.
     */
    private static Complex[] estimateComplexRootsWithRetries(final double[] poly) {
        try {
            return estimateComplexRoots(poly);
        } catch (final NumericalException | RuntimeException ignore) {
            // retry with the reversed polynomial
        }

        final var degree = poly.length - 1;
        final var reversed = new double[poly.length];
        for (var i = 0; i < poly.length; i++) {
            reversed[i] = poly[degree - i];
        }
        try {
            final var roots = estimateComplexRoots(reversed);
            for (final var root : roots) {
                final var modulus2 = root.getReal() * root.getReal()
                        + root.getImaginary() * root.getImaginary();
                root.setRealAndImaginary(root.getReal() / modulus2, -root.getImaginary() / modulus2);
            }
            return roots;
        } catch (final NumericalException | RuntimeException ignore) {
            // retry with a shifted variable
        }

        try {
            final var roots = estimateComplexRoots(shift(poly, ROOT_SHIFT));
            for (final var root : roots) {
                root.setReal(root.getReal() + ROOT_SHIFT);
            }
            return roots;
        } catch (final NumericalException | RuntimeException ignore) {
            return null;
        }
    }

    /**
     * Finds the real roots of a polynomial by isolation and bracketing, as a
     * fallback when Laguerre's method fails.
     * <p>
     * Real roots of the derivative (found recursively) split the interval
     * {@code [-B, B]}, where {@code B = 1 + max_i |p_i / p_n|} is the Cauchy
     * bound containing every root, into intervals where the polynomial is
     * monotonic, so that each of them contains at most one simple root, which
     * is found with {@link BrentSingleRootEstimator} when the polynomial
     * changes its sign at the ends of the interval. Critical points where the
     * polynomial vanishes (up to rounding errors) are also returned as
     * (multiple) roots.
     *
     * @param poly polynomial. Its leading coefficient must be non-zero and its
     *             degree must be at least one.
     * @return real roots, sorted in ascending order.
     */
    private static double[] isolateRealRoots(final Polynomial poly) {
        final var params = poly.getPolyParams();
        final var degree = params.length - 1;
        final var leading = params[degree];
        if (degree == 1) {
            return new double[]{-params[0] / leading};
        }

        final var criticalPoints = isolateRealRoots(poly.derivativeAndReturnNew());

        var bound = 0.0;
        for (var i = 0; i < degree; i++) {
            bound = Math.max(bound, Math.abs(params[i] / leading));
        }
        bound += 1.0;

        final var ends = new double[criticalPoints.length + 2];
        ends[0] = -bound;
        var numEnds = 1;
        for (final var criticalPoint : criticalPoints) {
            if (criticalPoint > ends[numEnds - 1] && criticalPoint < bound) {
                ends[numEnds] = criticalPoint;
                numEnds++;
            }
        }
        ends[numEnds] = bound;
        numEnds++;

        // sum of the absolute values of the terms, which bounds the rounding error of an evaluation
        final var absolute = new double[params.length];
        for (var i = 0; i < params.length; i++) {
            absolute[i] = Math.abs(params[i]);
        }
        final var absolutePoly = new Polynomial(absolute);

        // each end may add a multiple root and each interval a simple root
        final var result = new double[2 * numEnds];
        var count = 0;
        for (var n = 0; n < numEnds; n++) {
            final var a = ends[n];
            final var fa = poly.evaluate(a);
            if (n > 0 && n < numEnds - 1
                    && Math.abs(fa) <= TOUCHING_ROOT_THRESHOLD * absolutePoly.evaluate(Math.abs(a))) {
                // critical point where the polynomial vanishes (multiple root)
                result[count] = a;
                count++;
                continue;
            }
            if (n == numEnds - 1) {
                continue;
            }
            final var b = ends[n + 1];
            final var fb = poly.evaluate(b);
            if (Math.signum(fa) * Math.signum(fb) < 0.0) {
                result[count] = findBracketedRoot(poly, a, b);
                count++;
            }
        }
        return Arrays.copyOf(result, count);
    }

    /**
     * Finds the root of a polynomial within an interval where it changes its
     * sign, using {@link BrentSingleRootEstimator}.
     *
     * @param poly polynomial.
     * @param a    lower end of the interval.
     * @param b    upper end of the interval.
     * @return root of the polynomial within the interval (the middle of the
     * interval if the estimation fails, which is later polished).
     */
    private static double findBracketedRoot(final Polynomial poly, final double a, final double b) {
        try {
            final var tolerance = Math.ulp(Math.max(Math.abs(a), Math.abs(b)));
            final var estimator = new BrentSingleRootEstimator(poly::evaluate, a, b, tolerance);
            estimator.estimate();
            return estimator.getRoot();
        } catch (final NumericalException | RuntimeException e) {
            return 0.5 * (a + b);
        }
    }

    /**
     * Estimates the complex roots of a polynomial (ascending order of powers)
     * using {@link LaguerrePolynomialRootsEstimator}.
     * <p>
     * Roots are polished, since unpolished roots may have errors (and spurious
     * imaginary parts) large enough to make real roots be discarded. This is
     * why {@link Polynomial#getRoots()} (which does not polish roots and
     * neglects coefficients below an absolute threshold) is not used.
     *
     * @param poly polynomial coefficients (ascending powers).
     * @return estimated roots.
     * @throws NumericalException if roots cannot be estimated.
     */
    private static Complex[] estimateComplexRoots(final double[] poly) throws NumericalException {
        final var complexPoly = new Complex[poly.length];
        for (var i = 0; i < poly.length; i++) {
            complexPoly[i] = new Complex(poly[i]);
        }
        final var estimator = new LaguerrePolynomialRootsEstimator(complexPoly, true);
        estimator.estimate();
        return estimator.getRoots();
    }

    /**
     * Computes the coefficients of {@code q(x) = p(x + t)} (ascending order of
     * powers).
     *
     * @param poly polynomial p.
     * @param t    shift of the variable.
     * @return coefficients of the shifted polynomial q.
     */
    private static double[] shift(final double[] poly, final double t) {
        final var result = new Polynomial(poly[poly.length - 1]);
        final var factor = new Polynomial(t, 1.0);
        for (var i = poly.length - 2; i >= 0; i--) {
            result.multiply(factor);
            result.getPolyParams()[0] += poly[i];
        }
        return result.getPolyParams();
    }

    /**
     * Computes the stationary point associated to a Lagrange multiplier, using
     * zero as the component along non-active axes.
     *
     * @param lambda Lagrange multiplier.
     * @param m      eigenvalue associated to each principal axis.
     * @param h      linear term along each principal axis.
     * @param w      query point along each principal axis.
     * @param active indicates the axes included in the polynomial.
     * @return stationary point, or null if the multiplier is a pole of an
     * active axis (handled as a hard case).
     */
    private static double[] computeStationaryPoint(
            final double lambda, final double[] m, final double[] h, final double[] w, final boolean[] active) {
        final var v = new double[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            if (active[k]) {
                final var den = 1.0 + lambda * m[k];
                if (Math.abs(den) < POLE_THRESHOLD) {
                    return null;
                }
                v[k] = (w[k] - lambda * h[k]) / den;
            }
        }
        return v;
    }

    /**
     * Adds candidates for the hard case, where the multiplier is the inverse of
     * an eigenvalue (negated) of an axis along which the query point has a
     * vanishing component, so that such component of the closest point is not
     * determined by the stationarity condition and is obtained from the
     * quadric equation instead.
     * <p>
     * These candidates are also added for axes along which the query point has
     * a small (but non-vanishing) component, where the polynomial in the
     * multiplier has nearly repeated roots that cannot be accurately estimated.
     * In such case the candidates are approximate (they lie on the quadric but
     * are not stationary), so only their refinement (see
     * {@link #refineStationaryPoint(double[], double[], double, double[], double[])})
     * may be accepted.
     *
     * @param m      eigenvalue associated to each principal axis.
     * @param h      linear term along each principal axis.
     * @param f      constant term.
     * @param w      query point along each principal axis.
     * @param active indicates the axes included in the polynomial.
     * @param best   array containing the coordinates and squared distance of
     *               the best candidate so far.
     */
    private static void addHardCaseCandidates(
            final double[] m, final double[] h, final double f, final double[] w, final boolean[] active,
            final double[] best) {
        for (var k = 0; k < DIMENSIONS; k++) {
            if (m[k] == 0.0 || h[k] != 0.0) {
                continue;
            }

            final var lambda = -1.0 / m[k];
            final var others = active.clone();
            others[k] = false;
            final var v = computeStationaryPoint(lambda, m, h, w, others);
            if (v == null) {
                continue;
            }
            final var value = evaluateCanonical(m, h, f, v);
            final var disc = -value / m[k];
            if (disc < 0.0) {
                continue;
            }

            // when the query point has a non-vanishing component along this axis, the candidate is approximate
            final var exact = !active[k];
            final var sqrtDisc = Math.sqrt(disc);
            v[k] = sqrtDisc;
            addCandidate(v, lambda, m, h, f, w, best, exact);
            v[k] = -sqrtDisc;
            addCandidate(v, lambda, m, h, f, w, best, exact);
        }
    }

    /**
     * Considers a candidate point and its refinement (see
     * {@link #refineStationaryPoint(double[], double[], double, double[], double[])})
     * as closest points. Each of them is discarded if it does not lie on the
     * quadric, and otherwise, if it is closer to the query point than the best
     * one so far, it is stored as the best candidate.
     *
     * @param v          candidate point along each principal axis.
     * @param lambda     Lagrange multiplier associated to the candidate point.
     * @param m          eigenvalue associated to each principal axis.
     * @param h          linear term along each principal axis.
     * @param f          constant term.
     * @param w          query point along each principal axis.
     * @param best       array containing the coordinates and squared distance
     *                   of the best candidate so far.
     * @param stationary true if the candidate is a stationary point (so that it
     *                   can be accepted even if its refinement fails), false if
     *                   it is an approximation that is only accepted once
     *                   refined.
     */
    private static void addCandidate(
            final double[] v, final double lambda, final double[] m, final double[] h, final double f,
            final double[] w, final double[] best, final boolean stationary) {
        if (stationary) {
            updateBest(v, m, h, f, w, best);
        }

        final var refined = Arrays.copyOf(v, DIMENSIONS + 1);
        refined[DIMENSIONS] = lambda;
        if (refineStationaryPoint(m, h, f, w, refined)) {
            updateBest(Arrays.copyOf(refined, DIMENSIONS), m, h, f, w, best);
        }
    }

    /**
     * Verifies that a candidate lies on the quadric and, if it is closer to the
     * query point than the best one so far, stores it as the best candidate.
     *
     * @param v    candidate point along each principal axis.
     * @param m    eigenvalue associated to each principal axis.
     * @param h    linear term along each principal axis.
     * @param f    constant term.
     * @param w    query point along each principal axis.
     * @param best array containing the coordinates and squared distance of the
     *             best candidate so far.
     */
    private static void updateBest(
            final double[] v, final double[] m, final double[] h, final double f, final double[] w,
            final double[] best) {
        if (!Arrays.stream(v).allMatch(Double::isFinite)) {
            return;
        }
        final var value = evaluateCanonical(m, h, f, v);
        if (Math.abs(value) > RESIDUAL_THRESHOLD * (1.0 + dot(v, v))) {
            return;
        }
        var sqrDist = 0.0;
        for (var k = 0; k < DIMENSIONS; k++) {
            final var diff = v[k] - w[k];
            sqrDist += diff * diff;
        }
        if (sqrDist < best[DIMENSIONS]) {
            System.arraycopy(v, 0, best, 0, DIMENSIONS);
            best[DIMENSIONS] = sqrDist;
        }
    }

    /**
     * Refines a stationary point and its Lagrange multiplier using Newton's
     * method on the Lagrange system {@code v - w + lambda * (M v + h) = 0},
     * {@code v'M v + 2 h'v + f = 0}, where {@code M = diag(m)}. Each Newton
     * step solves a 4x4 linear system with {@link com.irurueta.algebra.Utils}.
     *
     * @param m        eigenvalue associated to each principal axis.
     * @param h        linear term along each principal axis.
     * @param f        constant term.
     * @param w        query point along each principal axis.
     * @param solution array containing the initial point (3 values) and
     *                 multiplier, where the refined solution is stored.
     * @return true if the refinement converged to a finite solution within
     * {@link #NEWTON_ITERATIONS} iterations, false otherwise (in which case the
     * refined candidate must be rejected).
     */
    private static boolean refineStationaryPoint(
            final double[] m, final double[] h, final double f, final double[] w, final double[] solution) {
        final var size = DIMENSIONS + 1;
        final var jacobian = createSquareMatrix(size);
        final var residual = new double[size];
        for (var iter = 0; iter < NEWTON_ITERATIONS; iter++) {
            final var lambda = solution[DIMENSIONS];
            var norm2 = 0.0;
            jacobian.initialize(0.0);
            for (var r = 0; r < DIMENSIONS; r++) {
                final var normal = m[r] * solution[r] + h[r];
                jacobian.setElementAt(r, r, 1.0 + lambda * m[r]);
                jacobian.setElementAt(r, DIMENSIONS, normal);
                jacobian.setElementAt(DIMENSIONS, r, 2.0 * normal);
                residual[r] = -(solution[r] - w[r] + lambda * normal);
                norm2 += solution[r] * solution[r];
            }
            residual[DIMENSIONS] = -evaluateCanonical(m, h, f, solution);

            final double[] step;
            try {
                step = com.irurueta.algebra.Utils.solve(jacobian, residual);
            } catch (final AlgebraException e) {
                // singular system
                return false;
            }
            var step2 = 0.0;
            for (var r = 0; r < size; r++) {
                solution[r] += step[r];
                if (r < DIMENSIONS) {
                    step2 += step[r] * step[r];
                }
            }
            if (!Arrays.stream(solution).allMatch(Double::isFinite)) {
                return false;
            }
            if (step2 <= NEWTON_STEP_THRESHOLD * (1.0 + norm2)) {
                return true;
            }
        }
        // Newton did not converge: the candidate is rejected, so that a point that is neither stationary nor
        // exactly on the quadric can never be returned as the closest point
        return false;
    }

    /**
     * Builds the polynomial in lambda whose roots are the Lagrange multipliers
     * of the stationary points, including only active axes.
     *
     * @param m      eigenvalue associated to each principal axis.
     * @param h      linear term along each principal axis.
     * @param f      constant term.
     * @param w      query point along each principal axis.
     * @param active indicates the axes included in the polynomial.
     * @return polynomial in lambda.
     */
    private static Polynomial buildLambdaPolynomial(
            final double[] m, final double[] h, final double f, final double[] w, final boolean[] active) {
        final var squaredDenominators = new Polynomial[DIMENSIONS];
        final var result = new Polynomial(f);
        for (var k = 0; k < DIMENSIONS; k++) {
            final var den = new Polynomial(1.0, m[k]);
            squaredDenominators[k] = den.multiplyAndReturnNew(den);
            if (active[k]) {
                result.multiply(squaredDenominators[k]);
            }
        }

        for (var k = 0; k < DIMENSIONS; k++) {
            if (!active[k]) {
                continue;
            }
            // m_k (w_k - lambda h_k)^2 + 2 h_k (w_k - lambda h_k)(1 + lambda m_k)
            final var numerator = new Polynomial(w[k], -h[k]);
            final var den = new Polynomial(1.0, m[k]);
            final var term = numerator.multiplyAndReturnNew(numerator);
            term.multiplyByScalar(m[k]);
            term.add(numerator.multiplyAndReturnNew(den).multiplyByScalarAndReturnNew(2.0 * h[k]));
            for (var l = 0; l < DIMENSIONS; l++) {
                if (l != k && active[l]) {
                    term.multiply(squaredDenominators[l]);
                }
            }
            result.add(term);
        }
        return result;
    }

    /**
     * Evaluates the equation of a quadric expressed in principal axes as
     * {@code sum_i(m_i v_i^2 + 2 h_i v_i) + f}.
     *
     * @param m eigenvalue associated to each principal axis.
     * @param h linear term along each principal axis.
     * @param f constant term.
     * @param v point where the equation is evaluated.
     * @return value of the quadric equation.
     */
    private static double evaluateCanonical(final double[] m, final double[] h, final double f, final double[] v) {
        var value = f;
        for (var k = 0; k < DIMENSIONS; k++) {
            value += (m[k] * v[k] + 2.0 * h[k]) * v[k];
        }
        return value;
    }

    /**
     * Creates a square matrix.
     *
     * @param size   number of rows and columns.
     * @param values values of the matrix in row order. If none is provided, the
     *               matrix is filled with zeros.
     * @return a new square matrix.
     */
    private static Matrix createSquareMatrix(final int size, final double... values) {
        try {
            final var result = new Matrix(size, size);
            if (values.length > 0) {
                result.fromArray(values, false);
            }
            return result;
        } catch (final WrongSizeException e) {
            // never happens: size is always positive and matches the number of values
            throw new IllegalArgumentException(e);
        }
    }

    /**
     * Computes the eigenvalues and eigenvectors of a symmetric 3x3 matrix using
     * the cyclic Jacobi eigenvalue algorithm, which returns an orthonormal set
     * of eigenvectors even when eigenvalues are repeated.
     * <p>
     * irurueta-algebra provides no eigen-decomposition of symmetric matrices,
     * and its {@link SingularValueDecomposer} cannot be used instead: singular
     * values lose the sign of the eigenvalues, which cannot be recovered when
     * two eigenvalues have the same magnitude and opposite signs (e.g. the
     * hyperboloid {@code x^2 - y^2 + z^2 = 1}), since singular vectors of such
     * eigenvalues get mixed.
     *
     * @param matrix       symmetric matrix. It is not modified.
     * @param eigenvectors matrix where the eigenvectors will be stored as
     *                     columns.
     * @return eigenvalues, in the same order as the eigenvectors.
     */
    private static double[] symmetricEigenDecomposition(final Matrix matrix, final Matrix eigenvectors) {
        final var a = new Matrix(matrix);
        Matrix.identity(eigenvectors);
        final var total = com.irurueta.algebra.Utils.normF(a);

        for (var sweep = 0; sweep < MAX_JACOBI_SWEEPS; sweep++) {
            var off = 0.0;
            for (var p = 0; p < DIMENSIONS - 1; p++) {
                for (var q = p + 1; q < DIMENSIONS; q++) {
                    off += a.getElementAt(p, q) * a.getElementAt(p, q);
                }
            }
            if (off <= JACOBI_THRESHOLD * total * total) {
                break;
            }
            for (var p = 0; p < DIMENSIONS - 1; p++) {
                for (var q = p + 1; q < DIMENSIONS; q++) {
                    if (a.getElementAt(p, q) != 0.0) {
                        applyJacobiRotation(a, eigenvectors, p, q);
                    }
                }
            }
        }
        return new double[]{a.getElementAt(0, 0), a.getElementAt(1, 1), a.getElementAt(2, 2)};
    }

    /**
     * Applies a Jacobi rotation that annihilates element (p, q) of a symmetric
     * matrix, and accumulates such rotation into the eigenvectors.
     *
     * @param a            symmetric matrix being diagonalized.
     * @param eigenvectors accumulated eigenvectors (as columns).
     * @param p            row of the element to annihilate.
     * @param q            column of the element to annihilate.
     */
    private static void applyJacobiRotation(final Matrix a, final Matrix eigenvectors, final int p, final int q) {
        final var theta = (a.getElementAt(q, q) - a.getElementAt(p, p)) / (2.0 * a.getElementAt(p, q));
        final var t = (theta >= 0.0 ? 1.0 : -1.0) / (Math.abs(theta) + Math.sqrt(theta * theta + 1.0));
        final var c = 1.0 / Math.sqrt(t * t + 1.0);
        final var s = t * c;

        for (var k = 0; k < DIMENSIONS; k++) {
            final var akp = a.getElementAt(k, p);
            final var akq = a.getElementAt(k, q);
            a.setElementAt(k, p, c * akp - s * akq);
            a.setElementAt(k, q, s * akp + c * akq);
        }
        for (var k = 0; k < DIMENSIONS; k++) {
            final var apk = a.getElementAt(p, k);
            final var aqk = a.getElementAt(q, k);
            a.setElementAt(p, k, c * apk - s * aqk);
            a.setElementAt(q, k, s * apk + c * aqk);
        }
        for (var k = 0; k < DIMENSIONS; k++) {
            final var vkp = eigenvectors.getElementAt(k, p);
            final var vkq = eigenvectors.getElementAt(k, q);
            eigenvectors.setElementAt(k, p, c * vkp - s * vkq);
            eigenvectors.setElementAt(k, q, s * vkp + c * vkq);
        }
    }

    /**
     * Expresses a vector in the principal axes of a quadric (i.e. computes
     * {@code R'x}).
     *
     * @param rotation matrix whose columns are the principal axes.
     * @param x        vector to be rotated.
     * @return rotated vector.
     */
    private static double[] rotateToPrincipalAxes(final Matrix rotation, final double[] x) {
        final var result = new double[DIMENSIONS];
        for (var k = 0; k < DIMENSIONS; k++) {
            for (var r = 0; r < DIMENSIONS; r++) {
                result[k] += rotation.getElementAt(r, k) * x[r];
            }
        }
        return result;
    }

    /**
     * Expresses a vector given in the principal axes of a quadric in the
     * original frame (i.e. computes {@code Ru}).
     *
     * @param rotation matrix whose columns are the principal axes.
     * @param u        vector expressed in the principal axes.
     * @return vector expressed in the original frame.
     */
    private static double[] rotateFromPrincipalAxes(final Matrix rotation, final double[] u) {
        final var result = new double[DIMENSIONS];
        for (var r = 0; r < DIMENSIONS; r++) {
            for (var k = 0; k < DIMENSIONS; k++) {
                result[r] += rotation.getElementAt(r, k) * u[k];
            }
        }
        return result;
    }

    /**
     * Computes the dot product of two 3D vectors.
     *
     * @param u first vector.
     * @param v second vector.
     * @return dot product.
     */
    private static double dot(final double[] u, final double[] v) {
        return u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    }

    /**
     * Computes the cross product of two 3D vectors.
     *
     * @param u first vector.
     * @param v second vector.
     * @return cross product.
     */
    private static double[] cross(final double[] u, final double[] v) {
        return new double[]{
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0]};
    }
}
