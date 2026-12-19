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
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.roots.LaguerrePolynomialRootsEstimator;
import com.irurueta.numerical.roots.RootEstimationException;

import java.io.Serializable;
import java.util.Arrays;


/**
 * This class contains the implementation of a conic.
 */
@SuppressWarnings("DuplicatedCode")
public class Conic extends BaseConic implements Serializable {

    /**
     * Minimum absolute value of a denominator (1 + lambda * eigenvalue) or of
     * an eigenvalue for it to be considered non-zero when computing closest
     * points.
     */
    private static final double POLE_THRESHOLD = 1e-10;

    /**
     * Maximum number of Newton steps used to project onto the conic a candidate that does not satisfy the residual
     * check.
     */
    private static final int MAX_PROJECTION_STEPS = 10;

    /**
     * Maximum relative displacement allowed when projecting an inaccurate candidate onto the conic.
     */
    private static final double MAX_PROJECTION_DISPLACEMENT = 1e-3;

    /**
     * Maximum number of Newton steps used to polish the roots of the polynomial in lambda.
     */
    private static final int MAX_NEWTON_STEPS = 100;

    /**
     * Relative threshold to consider that a component of the right hand side of
     * the stationarity condition vanishes (hard case). It is deliberately loose (1e-6): when the query point is
     * that close to a symmetry axis the roots of the polynomial in lambda are almost double and only accurate to
     * about sqrt(machine epsilon), so the closed form candidates of the hard case are also evaluated to make sure
     * that the symmetric solutions are always tried.
     */
    private static final double HARD_CASE_THRESHOLD = 1e-6;

    /**
     * Maximum relative residual of the conic equation for a candidate point to
     * be accepted as locus of the conic.
     */
    private static final double RESIDUAL_THRESHOLD = 1e-6;

    /**
     * Ratio between the smallest and largest (in absolute value) eigenvalues of
     * the quadratic part of a conic below which the conic is treated as a
     * parabola when computing closest points.
     */
    private static final double PARABOLA_THRESHOLD = 1e-9;

    /**
     * Constructor.
     */
    public Conic() {
        super();
    }

    /**
     * Constructor of this class. This constructor accepts every parameter
     * describing a conic (parameters a, b, c, d, e, f).
     *
     * @param a Parameter A of the conic.
     * @param b Parameter B of the conic.
     * @param c Parameter C of the conic.
     * @param d Parameter D of the conic.
     * @param e Parameter E of the conic.
     * @param f Parameter F of the conic.
     */
    public Conic(final double a, final double b, final double c, final double d, final double e, final double f) {
        super(a, b, c, d, e, f);
    }

    /**
     * This method sets the matrix used to describe a conic.
     * This matrix must be 3x3 and symmetric.
     *
     * @param m 3x3 Matrix describing the conic.
     * @throws IllegalArgumentException    Raised when the size of the matrix is
     *                                     not 3x3.
     * @throws NonSymmetricMatrixException Raised when the conic matrix is not
     *                                     symmetric.
     */
    public Conic(final Matrix m) throws NonSymmetricMatrixException {
        super(m);
    }

    /**
     * Copy constructor. Creates a copy of provided conic, including its normalization flag.
     *
     * @param other conic to copy from.
     * @throws NullPointerException if {@code other} is {@code null}.
     */
    public Conic(final Conic other) {
        super();
        copyFrom(other);
    }

    /**
     * Creates conic where provided points are contained (are locus).
     *
     * @param point1 1st point.
     * @param point2 2nd point.
     * @param point3 3rd point.
     * @param point4 4th point.
     * @param point5 5th point.
     * @throws CoincidentPointsException Raised if points are coincident or
     *                                   produce a degenerated configuration.
     */
    public Conic(final Point2D point1, final Point2D point2, final Point2D point3, final Point2D point4,
                 final Point2D point5) throws CoincidentPointsException {
        setParametersFromPoints(point1, point2, point3, point4, point5);
    }

    /**
     * Creates a copy of this conic.
     *
     * @return a new conic with the same state.
     */
    @Override
    public Conic copy() {
        return new Conic(this);
    }

    /**
     * Checks if the given point is locus (lies within) this conic.
     *
     * @param point     Point to be checked.
     * @param threshold Threshold of distance to determine whether the
     *                  point is locus of the conic or not. Threshold might be needed because of
     *                  machine precision issues. If not provided DEFAULT_LOCUS_THRESHOLD will be
     *                  used instead.
     * @return True if the point lies within this conic, false otherwise.
     * @throws IllegalArgumentException Raised if threshold is negative.
     */
    public boolean isLocus(final Point2D point, final double threshold) {
        if (threshold < MIN_THRESHOLD) {
            throw new IllegalArgumentException();
        }

        try {
            normalize();
            final var c = asMatrix();
            final var homPoint = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            point.normalize();
            homPoint.setElementAt(0, 0, point.getHomX());
            homPoint.setElementAt(1, 0, point.getHomY());
            homPoint.setElementAt(2, 0, point.getHomW());
            final var locusMatrix = homPoint.transposeAndReturnNew();
            locusMatrix.multiply(c);
            locusMatrix.multiply(homPoint);

            return Math.abs(locusMatrix.getElementAt(0, 0)) < threshold;
        } catch (final WrongSizeException ignore) {
            return false;
        }
    }

    /**
     * Checks if the given point is locus (lies within) this conic.
     *
     * @param point Point to be checked.
     * @return True if the point lies within this conic, false otherwise.
     * @see #isLocus(Point2D, double)
     */
    public boolean isLocus(final Point2D point) {
        return isLocus(point, DEFAULT_LOCUS_THRESHOLD);
    }

    /**
     * Computes the angle between two 2D points using this conic as a geometry
     * base.
     *
     * @param pointA First point.
     * @param pointB Second point.
     * @return Angle between provided points given in radians..
     */
    public double angleBetweenPoints(final Point2D pointA, final Point2D pointB) {
        try {
            // retrieve conic as matrix
            normalize();
            final var c = asMatrix();
            final var transHomPointA = new Matrix(1, Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH);
            pointA.normalize();
            transHomPointA.setElementAt(0, 0, pointA.getHomX());
            transHomPointA.setElementAt(0, 1, pointA.getHomY());
            transHomPointA.setElementAt(0, 2, pointA.getHomW());

            final var tmp = transHomPointA.multiplyAndReturnNew(c);
            // This is
            // homPointA' * C * homPointA
            tmp.multiply(transHomPointA.transposeAndReturnNew());

            final var normA = tmp.getElementAt(0, 0);

            final var homPointB = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            pointB.normalize();
            homPointB.setElementAt(0, 0, pointB.getHomX());
            homPointB.setElementAt(1, 0, pointB.getHomY());
            homPointB.setElementAt(2, 0, pointB.getHomW());

            homPointB.transpose(tmp);
            tmp.multiply(c);
            tmp.multiply(homPointB);

            final var normB = tmp.getElementAt(0, 0);

            transHomPointA.multiply(c);
            transHomPointA.multiply(homPointB);
            // This is homPointA' * C * homPointB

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
     * this conic.
     *
     * @param pointA    First point.
     * @param pointB    Second point.
     * @param threshold Threshold to determine whether the points are
     *                  perpendicular or not. If the dot product between provided points and this
     *                  conic is greater than provided threshold, then points won't be assumed to
     *                  be perpendicular. Threshold is provided because of machine precision
     *                  limits, if not provided DEFAULT_PERPENDICULAR_THRESHOLD will be used
     *                  instead.
     * @return True if points are perpendicular, false otherwise.
     * @throws IllegalArgumentException Raised if threshold is negative.
     */
    public boolean arePerpendicularPoints(final Point2D pointA, final Point2D pointB, final double threshold) {
        try {
            // retrieve conic as matrix
            final var transHomPointA = new Matrix(1, Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH);
            pointA.normalize();
            transHomPointA.setElementAt(0, 0, pointA.getHomX());
            transHomPointA.setElementAt(0, 1, pointA.getHomY());
            transHomPointA.setElementAt(0, 2, pointA.getHomW());

            final var homPointB = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            pointB.normalize();
            homPointB.setElementAt(0, 0, pointB.getHomX());
            homPointB.setElementAt(1, 0, pointB.getHomY());
            homPointB.setElementAt(2, 0, pointB.getHomW());

            normalize();
            final var c = asMatrix();
            transHomPointA.multiply(c);
            transHomPointA.multiply(homPointB);
            // This is homPointA' * C * homPointB

            final var perpend = transHomPointA.getElementAt(0, 0);

            return Math.abs(perpend) < threshold;
        } catch (final WrongSizeException ignore) {
            // This will never happen
            return false;
        }
    }

    /**
     * Sets the values of the dual conic corresponding to this conic instance
     * into provided dualConic instance.
     * The dual conic is equal to the inverse of the conic matrix.
     *
     * @param dualConic Dual conic instance where the values of the dual conic
     *                  of this conic instance will be stored.
     * @throws DualConicNotAvailableException Raised if the dual conic does not
     *                                        exist because this conic instance is degenerate (its inverse cannot be
     *                                        computed).
     */
    public void dualConic(final DualConic dualConic) throws DualConicNotAvailableException {

        final var conicMatrix = asMatrix();
        try {
            final var invMatrix = Utils.inverse(conicMatrix);

            // ensure that resulting matrix after inversion is symmetric
            // by computing the mean of off-diagonal elements
            final var a = invMatrix.getElementAt(0, 0);
            final var b = 0.5 * (invMatrix.getElementAt(0, 1) + invMatrix.getElementAt(1, 0));
            final var c = invMatrix.getElementAt(1, 1);
            final var d = 0.5 * (invMatrix.getElementAt(0, 2) + invMatrix.getElementAt(2, 0));
            final var e = 0.5 * (invMatrix.getElementAt(1, 2) + invMatrix.getElementAt(2, 1));
            final var f = invMatrix.getElementAt(2, 2);
            dualConic.setParameters(a, b, c, d, e, f);
        } catch (final AlgebraException e) {
            throw new DualConicNotAvailableException(e);
        }
    }

    /**
     * Computes the dual conic of this conic.
     * The dual conic is equal to the inverse of the conic matrix.
     *
     * @return A new DualConic corresponding to the dual conic of this instance.
     * @throws DualConicNotAvailableException Raised if the dual conic does not
     *                                        exist because this conic instance is degenerate (its inverse cannot be
     *                                        computed).
     */
    public DualConic getDualConic() throws DualConicNotAvailableException {
        final var dualConic = new DualConic();
        dualConic(dualConic);
        return dualConic;
    }

    /**
     * Returns the ConicType of this conic.
     *
     * @return A ConicType describing the type of this conic. It can be
     * one of the following: ELLIPSE_CONIC_TYPE, CIRCLE_CONIC_TYPE,
     * PARABOLA_CONIC_TYPE, HYPERBOLA_CONIC_TYPE and
     * RECTANGULAR_HYPERBOLA_CONIC_TYPE.
     */
    public ConicType getConicType() {
        // computes and evaluates the following expression: b^2 - 4ac
        final var expression = (b * b) - (a * c);

        if (expression < 0) {
            // conics are homogeneous, so a tolerance relative to the magnitude of the
            // conic parameters is used to keep the result independent of scale
            final var tolerance = DEFAULT_LOCUS_THRESHOLD * Math.max(Math.abs(a), Math.abs(c));
            if (Math.abs(a - c) <= tolerance && Math.abs(b) <= tolerance) {
                return ConicType.CIRCLE_CONIC_TYPE;
            } else {
                return ConicType.ELLIPSE_CONIC_TYPE;
            }
        } else if (expression == 0) {
            return ConicType.PARABOLA_CONIC_TYPE;
        } else {
            // expression > 0
            if ((a + c) == 0) {
                return ConicType.RECTANGULAR_HYPERBOLA_CONIC_TYPE;
            } else {
                return ConicType.HYPERBOLA_CONIC_TYPE;
            }
        }
    }

    /**
     * Sets parameters of this conic so that provided points lie within it (are
     * locus).
     *
     * @param point1 1st point.
     * @param point2 2nd point.
     * @param point3 3rd point.
     * @param point4 4th point.
     * @param point5 5th point.
     * @throws CoincidentPointsException Raised if points are coincident or
     *                                   produce a degenerated configuration.
     */
    public final void setParametersFromPoints(
            final Point2D point1, final Point2D point2, final Point2D point3, final Point2D point4,
            final Point2D point5) throws CoincidentPointsException {

        // normalize points to increase accuracy
        point1.normalize();
        point2.normalize();
        point3.normalize();
        point4.normalize();
        point5.normalize();

        try {
            // each point belonging to a conic follows equation:
            // p' * C * p = 0 ==>
            // x^2 + y^2 + w^2 + 2*x*y + 2*x*w + 2*y*w = 0
            final var m = new Matrix(5, 6);
            var x = point1.getHomX();
            var y = point1.getHomY();
            var w = point1.getHomW();
            m.setElementAt(0, 0, x * x);
            m.setElementAt(0, 1, 2.0 * x * y);
            m.setElementAt(0, 2, y * y);
            m.setElementAt(0, 3, 2.0 * x * w);
            m.setElementAt(0, 4, 2.0 * y * w);
            m.setElementAt(0, 5, w * w);
            x = point2.getHomX();
            y = point2.getHomY();
            w = point2.getHomW();
            m.setElementAt(1, 0, x * x);
            m.setElementAt(1, 1, 2.0 * x * y);
            m.setElementAt(1, 2, y * y);
            m.setElementAt(1, 3, 2.0 * x * w);
            m.setElementAt(1, 4, 2.0 * y * w);
            m.setElementAt(1, 5, w * w);
            x = point3.getHomX();
            y = point3.getHomY();
            w = point3.getHomW();
            m.setElementAt(2, 0, x * x);
            m.setElementAt(2, 1, 2.0 * x * y);
            m.setElementAt(2, 2, y * y);
            m.setElementAt(2, 3, 2.0 * x * w);
            m.setElementAt(2, 4, 2.0 * y * w);
            m.setElementAt(2, 5, w * w);
            x = point4.getHomX();
            y = point4.getHomY();
            w = point4.getHomW();
            m.setElementAt(3, 0, x * x);
            m.setElementAt(3, 1, 2.0 * x * y);
            m.setElementAt(3, 2, y * y);
            m.setElementAt(3, 3, 2.0 * x * w);
            m.setElementAt(3, 4, 2.0 * y * w);
            m.setElementAt(3, 5, w * w);
            x = point5.getHomX();
            y = point5.getHomY();
            w = point5.getHomW();
            m.setElementAt(4, 0, x * x);
            m.setElementAt(4, 1, 2.0 * x * y);
            m.setElementAt(4, 2, y * y);
            m.setElementAt(4, 3, 2.0 * x * w);
            m.setElementAt(4, 4, 2.0 * y * w);
            m.setElementAt(4, 5, w * w);

            // normalize each row to increase accuracy
            final var row = new double[6];
            double rowNorm;

            for (var j = 0; j < 5; j++) {
                m.getSubmatrixAsArray(j, 0, j, 5, row);
                rowNorm = Utils.normF(row);
                for (var i = 0; i < 6; i++) {
                    m.setElementAt(j, i, m.getElementAt(j, i) / rowNorm);
                }
            }

            final var decomposer = new SingularValueDecomposer(m);
            decomposer.decompose();

            if (decomposer.getRank() < 5) {
                throw new CoincidentPointsException();
            }

            // the right null-space of m contains the parameters a, b, c, d, e ,f
            // of the conic
            final var v = decomposer.getV();

            final var a = v.getElementAt(0, 5);
            final var b = v.getElementAt(1, 5);
            final var c = v.getElementAt(2, 5);
            final var d = v.getElementAt(3, 5);
            final var e = v.getElementAt(4, 5);
            final var f = v.getElementAt(5, 5);

            setParameters(a, b, c, d, e, f);
        } catch (final AlgebraException ex) {
            throw new CoincidentPointsException(ex);
        }
    }

    /**
     * Returns a line tangent to this conic at provided point. Provided point
     * must be locus of this conic, otherwise a NotLocusException will be thrown.
     *
     * @param point a locus point of this conic.
     * @return A 2D line tangent to this conic at provided point.
     * @throws NotLocusException if provided point is not locus of this conic up
     *                           to DEFAULT_LOCUS_THRESHOLD.
     */
    public Line2D getTangentLineAt(final Point2D point) throws NotLocusException {
        final var line = new Line2D();
        tangentLineAt(point, line, DEFAULT_LOCUS_THRESHOLD);
        return line;
    }

    /**
     * Computes a line tangent to this conic at provided point. Provided point
     * must be locus of this conic, otherwise a NotLocusException will be thrown.
     *
     * @param point     a locus point of this conic.
     * @param line      instance of a 2D line where result will be stored.
     * @param threshold threshold to determine if provided point is locus.
     * @throws NotLocusException        if provided point is not locus of this conic up
     *                                  to provided threshold.
     * @throws IllegalArgumentException if provided threshold is negative.
     */
    public void tangentLineAt(final Point2D point, final Line2D line, final double threshold) throws NotLocusException {
        if (!isLocus(point, threshold)) {
            throw new NotLocusException();
        }

        point.normalize();
        normalize();

        final var c = asMatrix();

        try {
            final var p = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            p.setElementAt(0, 0, point.getHomX());
            p.setElementAt(1, 0, point.getHomY());
            p.setElementAt(2, 0, point.getHomW());

            c.multiply(p);
        } catch (final WrongSizeException ignore) {
            // never happens
        }

        line.setParameters(c.getElementAt(0, 0), c.getElementAt(1, 0),
                c.getElementAt(2, 0));
    }

    /**
     * Gets the intersections of provided line with this conic, using
     * {@link #DEFAULT_LOCUS_THRESHOLD} as threshold to detect tangent lines and
     * lines contained in the conic.
     * <p>
     * See {@link #intersections(Line2D, Point2D, Point2D, double)} for details
     * about the algorithm, outcomes and references.
     *
     * @param line line to be intersected with this conic.
     * @return array containing one point (tangent line) or two points
     * (secant line) where the line meets this conic. Returned points are
     * {@link HomogeneousPoint2D} instances, so they can be at infinity.
     * @throws NoIntersectionException if the line does not intersect this conic
     *                                 on real points, or the line is contained in this conic (which
     *                                 is then degenerate), so that the intersection is not a set of
     *                                 up to two points.
     * @throws NullPointerException    if provided line is null.
     */
    public Point2D[] getIntersections(final Line2D line) throws NoIntersectionException {
        return getIntersections(line, DEFAULT_LOCUS_THRESHOLD);
    }

    /**
     * Gets the intersections of provided line with this conic.
     * <p>
     * See {@link #intersections(Line2D, Point2D, Point2D, double)} for details
     * about the algorithm, outcomes and references.
     *
     * @param line      line to be intersected with this conic.
     * @param threshold threshold (relative to the scale of the quadratic
     *                  equation described in
     *                  {@link #intersections(Line2D, Point2D, Point2D, double)})
     *                  to determine whether the line is tangent to this conic
     *                  or is contained in it.
     * @return array containing one point (tangent line) or two points
     * (secant line) where the line meets this conic. Returned points are
     * {@link HomogeneousPoint2D} instances, so they can be at infinity.
     * @throws NoIntersectionException  if the line does not intersect this conic
     *                                  on real points, or the line is contained in this conic (which
     *                                  is then degenerate), so that the intersection is not a set of
     *                                  up to two points.
     * @throws IllegalArgumentException if provided threshold is negative.
     * @throws NullPointerException     if provided line is null.
     */
    public Point2D[] getIntersections(final Line2D line, final double threshold) throws NoIntersectionException {
        final var result1 = new HomogeneousPoint2D();
        final var result2 = new HomogeneousPoint2D();
        final var count = intersections(line, result1, result2, threshold);
        return count == 1 ? new Point2D[]{result1} : new Point2D[]{result1, result2};
    }

    /**
     * Computes the intersections of provided line with this conic, which are
     * up to two points.
     * <p>
     * A line {@code l} meets a conic {@code C} at the points {@code p} that
     * fulfill both {@code l'p = 0} and {@code p'Cp = 0}. Let {@code p1} and
     * {@code p2} be an orthonormal basis of the null-space of {@code l'}, so
     * that any point of the line (including its point at infinity) can be
     * written, in homogeneous coordinates, as {@code p = s*p1 + t*p2}. Using
     * the symmetry of {@code C}, the conic equation becomes the homogeneous
     * quadratic equation
     * <pre>
     *     s^2 * S(p1, p1) + 2 * s * t * S(p1, p2) + t^2 * S(p2, p2) = 0
     * </pre>
     * where {@code S(u, v) = u'Cv}. This is the homogeneous version of
     * equation 1.44 of the reference below (which uses {@code m + lambda*m'}
     * and thus requires {@code t != 0}). Its discriminant
     * {@code S(p1, p2)^2 - S(p1, p1) * S(p2, p2)} determines the outcome:
     * <ul>
     *     <li>positive: the line is secant and meets the conic at two distinct
     *     real points, which are returned in {@code result1} and
     *     {@code result2}. The method returns 2.</li>
     *     <li>zero up to provided threshold: the line is tangent to the conic
     *     (double root) and the single point of contact is returned in
     *     {@code result1}; {@code result2} is left untouched. The method
     *     returns 1.</li>
     *     <li>negative: the roots are complex, so the line does not meet the
     *     conic on real points and a {@link NoIntersectionException} is
     *     thrown.</li>
     *     <li>zero up to provided threshold, and additionally the trace of the
     *     quadratic's matrix ({@code S(p1, p1) + S(p2, p2)}) is also zero up to
     *     the same threshold: the quadratic is identically zero, so the whole
     *     line is contained in this conic, which is then degenerate. The
     *     intersection is not a set of up to two points, so a
     *     {@link NoIntersectionException} is thrown. This is checked only once
     *     the discriminant itself is already within the tangency threshold, so
     *     it can never override a robustly secant or tangent classification.</li>
     * </ul>
     * Because the line is parametrized in homogeneous coordinates, points at
     * infinity (e.g. a line parallel to the axis of a parabola or to an
     * asymptote of a hyperbola) need no special treatment: they are returned
     * as points whose homogeneous {@code w} coordinate is (almost) zero.
     * <p>
     * Both the conic and the line are scaled to unit norm on private copies in
     * order to assess the threshold, so the outcome does not depend on the
     * scale of their parameters and neither this conic nor provided line are
     * modified.
     * <p>
     * Reference: A. Irurueta. "Fixed Scene 3D Reconstruction for Mobile
     * Applications" (PhD thesis, unpublished), section 1.2.6.1 "Line-conic
     * intersections", Proof 1.2, equations 1.34 to 1.44, printed pages 8-9
     * (the repository documentation lists it as the PhD report).
     *
     * @param line      line to be intersected with this conic.
     * @param result1   point where the first intersection will be stored. For
     *                  greater accuracy it is recommended to use an
     *                  {@link HomogeneousPoint2D} instance.
     * @param result2   point where the second intersection will be stored when
     *                  the line is secant to the conic. It is left untouched
     *                  otherwise. For greater accuracy it is recommended to use
     *                  an {@link HomogeneousPoint2D} instance.
     * @param threshold threshold (relative to the scale of the coefficients of
     *                  the quadratic equation described above) to determine
     *                  whether the line is tangent to this conic or is
     *                  contained in it.
     * @return number of intersections found (1 for a tangent line or 2 for a
     * secant line).
     * @throws NoIntersectionException  if the line does not intersect this conic
     *                                  on real points, or the line is contained in this conic.
     * @throws IllegalArgumentException if provided threshold is negative, or if
     *                                  {@code result1} and {@code result2} are the same instance (aliasing
     *                                  them would silently lose the first intersection point when the line
     *                                  is secant).
     * @throws NullPointerException     if provided line is null.
     */
    @SuppressWarnings("PMD.CompareObjectsWithEquals")
    public int intersections(
            final Line2D line, final Point2D result1, final Point2D result2, final double threshold)
            throws NoIntersectionException {
        if (threshold < MIN_THRESHOLD) {
            throw new IllegalArgumentException();
        }
        if (result1 == result2) {
            throw new IllegalArgumentException("result1 and result2 must be distinct instances");
        }

        final var points = computeLineIntersections(line, threshold);

        result1.setHomogeneousCoordinates(points[0][0], points[0][1], points[0][2]);
        if (points.length > 1) {
            result2.setHomogeneousCoordinates(points[1][0], points[1][1], points[1][2]);
        }
        return points.length;
    }

    /**
     * Gets the point of this conic that is closest to provided point, using
     * {@link #DEFAULT_LOCUS_THRESHOLD} as threshold to detect degenerate
     * conics.
     * <p>
     * See {@link #closestPoint(Point2D, Point2D, double)} for details about the
     * algorithm and its references. Provided point is not modified.
     *
     * @param point point whose closest point on this conic is wanted. It must be
     *              a finite point (i.e. not at infinity).
     * @return a new point containing the closest point of this conic.
     * @throws DegenerateConicException if this conic is degenerate or has no real
     *                                  points.
     * @throws IllegalArgumentException if provided point is not finite.
     */
    public Point2D getClosestPoint(final Point2D point) throws DegenerateConicException {
        return getClosestPoint(point, DEFAULT_LOCUS_THRESHOLD);
    }

    /**
     * Gets the point of this conic that is closest to provided point.
     * <p>
     * See {@link #closestPoint(Point2D, Point2D, double)} for details about the
     * algorithm and its references. Provided point is not modified.
     *
     * @param point     point whose closest point on this conic is wanted. It must
     *                  be a finite point (i.e. not at infinity).
     * @param threshold relative threshold used to detect degenerate conics.
     * @return a new point containing the closest point of this conic.
     * @throws DegenerateConicException if this conic is degenerate or has no real
     *                                  points.
     * @throws IllegalArgumentException if provided threshold is negative or
     *                                  provided point is not finite.
     */
    public Point2D getClosestPoint(final Point2D point, final double threshold) throws DegenerateConicException {
        final var result = Point2D.create();
        closestPoint(point, result, threshold);
        return result;
    }

    /**
     * Computes the point of this conic that is closest to provided point.
     * <p>
     * The conic is expressed as {@code x'Ax + 2g'x + f = 0}, where
     * {@code A = [[a, b], [b, c]]}, {@code g = (d, e)} and {@code x} are
     * inhomogeneous coordinates. The closest point {@code x} to a point
     * {@code p} is a stationary point of {@code |x - p|^2} subject to the conic
     * constraint, so the Lagrange multiplier method gives
     * {@code (I + lambda * A) x = p - lambda * g}.
     * <p>
     * Diagonalizing {@code A = R diag(m1, m2) R'} (closed form for a 2x2
     * matrix) and expressing {@code p} and {@code g} in the rotated frame
     * ({@code q = R'p}, {@code h = R'g}) gives
     * {@code u_i = (q_i - lambda * h_i) / (1 + lambda * m_i)}, and replacing
     * those values into the conic equation
     * {@code m1 u1^2 + m2 u2^2 + 2 h1 u1 + 2 h2 u2 + f = 0} yields, after
     * clearing denominators, a polynomial of degree at most 4 in
     * {@code lambda}. Its real roots (found with
     * {@link LaguerrePolynomialRootsEstimator}) give the candidate points; the
     * "hard case" where {@code 1 + lambda * m_i = 0} and {@code q_i - lambda *
     * h_i = 0} (e.g. a point on an axis of an ellipse near its center) is
     * handled separately, and the candidate nearest to {@code p} is
     * returned. Circles are solved in closed form (if the point is the center,
     * any point of the circle is equally close and the one along the positive
     * x axis from the center is returned). This formulation handles ellipses,
     * circles, parabolas and hyperbolas uniformly.
     * <p>
     * To make results and tolerances independent of the size and position of
     * the conic, the computation is done in a canonical frame whose origin is
     * the center (ellipses, hyperbolas) or the vertex (parabolas) of the conic
     * and whose unit length is a characteristic length of the conic (largest
     * semi-axis or focal parameter).
     * <p>
     * References:
     * <ul>
     * <li>D. Eberly. "Distance from a Point to an Ellipse, an Ellipsoid, or a
     * Hyperellipsoid". Geometric Tools, 2013 (last modified 2020).
     * <a href="https://www.geometrictools.com/Documentation/DistancePointEllipseEllipsoid.pdf">
     * https://www.geometrictools.com/Documentation/DistancePointEllipseEllipsoid.pdf</a>
     * (normal of the closest point directed towards the query point,
     * stationarity condition in terms of a scalar multiplier, hard case of
     * points on the axes of the ellipse).</li>
     * <li>"Conic section". Wikipedia.
     * <a href="https://en.wikipedia.org/wiki/Conic_section">
     * https://en.wikipedia.org/wiki/Conic_section</a> (matrix form of a conic
     * and classification of conics and degenerate conics).</li>
     * </ul>
     * Provided point is not modified.
     *
     * @param point     point whose closest point on this conic is wanted. It must
     *                  be a finite point (i.e. not at infinity).
     * @param result    instance where the closest point will be stored.
     * @param threshold relative threshold used to detect degenerate conics (the
     *                  value of the conic equation at its center, or the linear
     *                  term along the axis of a parabola, must be larger than
     *                  this fraction of the terms it is computed from) and
     *                  circles.
     * @throws DegenerateConicException if this conic is degenerate (singular
     *                                  matrix, such as a point or a pair of lines)
     *                                  or has no real points (imaginary ellipse).
     * @throws IllegalArgumentException if provided threshold is negative or
     *                                  provided point is not finite.
     */
    public void closestPoint(final Point2D point, final Point2D result, final double threshold)
            throws DegenerateConicException {
        if (threshold < MIN_THRESHOLD) {
            throw new IllegalArgumentException();
        }

        final var px = point.getInhomX();
        final var py = point.getInhomY();
        if (!Double.isFinite(px) || !Double.isFinite(py)) {
            throw new IllegalArgumentException();
        }

        final var x = computeClosestPoint(px, py, threshold);
        result.setInhomogeneousCoordinates(x[0], x[1]);
    }

    /**
     * Gets the shortest (euclidean) distance from provided point to this conic,
     * using {@link #DEFAULT_LOCUS_THRESHOLD} as threshold to detect degenerate
     * conics.
     * <p>
     * See {@link #closestPoint(Point2D, Point2D, double)} for details about the
     * algorithm and its references.
     *
     * @param point point to compute the distance from. It must be a finite
     *              point (i.e. not at infinity).
     * @return shortest distance to this conic (non-negative).
     * @throws DegenerateConicException if this conic is degenerate or has no real
     *                                  points.
     * @throws IllegalArgumentException if provided point is not finite.
     */
    public double getShortestDistance(final Point2D point) throws DegenerateConicException {
        return getShortestDistance(point, DEFAULT_LOCUS_THRESHOLD);
    }

    /**
     * Gets the shortest (euclidean) distance from provided point to this conic.
     * <p>
     * See {@link #closestPoint(Point2D, Point2D, double)} for details about the
     * algorithm and its references.
     *
     * @param point     point to compute the distance from. It must be a finite
     *                  point (i.e. not at infinity).
     * @param threshold relative threshold used to detect degenerate conics.
     * @return shortest distance to this conic (non-negative).
     * @throws DegenerateConicException if this conic is degenerate or has no real
     *                                  points.
     * @throws IllegalArgumentException if provided threshold is negative or
     *                                  provided point is not finite.
     */
    public double getShortestDistance(final Point2D point, final double threshold) throws DegenerateConicException {
        final var closest = getClosestPoint(point, threshold);
        return point.distanceTo(closest);
    }

    /**
     * Creates a canonical instance of the absolute conic in the metric stratum.
     * The absolute conic in the metric stratum is the intersection of the
     * absolute quadric with the plane at the infinity.
     * Both the absolute conic and the dual absolute conic define orthogonality
     * in the metric stratum, and in a purely metric stratum (i.e. when camera
     * is correctly calibrated), their canonical value is equal to the identity.
     *
     * @return a canonical instance of the absolute conic.
     */
    public static Conic createCanonicalAbsoluteConic() {
        return new Conic(1.0, 0.0, 1.0, 0.0, 0.0, 1.0);
    }

    /**
     * Polishes a real root of a polynomial with Newton steps.
     * Near double roots (which appear when a query point is almost on an axis of
     * a conic) Laguerre's roots are only accurate to about the square root of
     * the machine precision and Newton converges slowly, so many steps may be
     * needed. A step is only accepted while it is finite and does not increase
     * the absolute value of the polynomial, so that a step overshooting where
     * the derivative is tiny cannot move the root to a neighbouring root or make
     * it diverge: the best value found is returned instead.
     * Package-private so that its safeguards can be tested.
     *
     * @param poly   polynomial coefficients (ascending powers).
     * @param lambda initial estimate of the root.
     * @return polished root.
     */
    static double polishRoot(final double[] poly, final double lambda) {
        var current = lambda;
        var ev = evaluatePolynomial(poly, current);
        for (var i = 0; i < MAX_NEWTON_STEPS && ev[0] != 0.0 && ev[1] != 0.0; i++) {
            final var step = ev[0] / ev[1];
            final var next = current - step;
            if (!Double.isFinite(next)) {
                break;
            }
            final var nextEv = evaluatePolynomial(poly, next);
            if (Double.isNaN(nextEv[0]) || Math.abs(nextEv[0]) > Math.abs(ev[0])) {
                // step overshoots (or yields NaN): keep the best value so far
                break;
            }
            current = next;
            ev = nextEv;
            if (Math.abs(step) <= 1e-15 * Math.max(1.0, Math.abs(current))) {
                break;
            }
        }
        return current;
    }

    /**
     * Computes inhomogeneous coordinates of the point of a conic closest to
     * provided inhomogeneous coordinates, both expressed in the canonical frame
     * of the conic (see {@link #computeCanonicalFrame}), where the conic has
     * approximately unit size and is centered at the origin.
     * Package-private so that its handling of degenerate and near-axis cases can be tested.
     *
     * @param px        x coordinate of the query point.
     * @param py        y coordinate of the query point.
     * @param conic     conic parameters (a, b, c, d, e, f) in the canonical
     *                  frame.
     * @param threshold relative threshold to detect circles.
     * @return array containing x and y coordinates of the closest point.
     * @throws DegenerateConicException if no candidate point can be found.
     */
    static double[] computeClosestPointInCanonicalFrame(
            final double px, final double py, final double[] conic, final double threshold)
            throws DegenerateConicException {
        var norm = 0.0;
        for (final var value : conic) {
            norm += value * value;
        }
        norm = Math.sqrt(norm);
        if (norm == 0.0 || !Double.isFinite(norm)) {
            throw new DegenerateConicException();
        }
        final var na = conic[0] / norm;
        final var nb = conic[1] / norm;
        final var nc = conic[2] / norm;
        final var nd = conic[3] / norm;
        final var ne = conic[4] / norm;
        final var nf = conic[5] / norm;

        // eigen decomposition of A = [[a, b], [b, c]]
        final var mean = 0.5 * (na + nc);
        final var rad = Math.hypot(0.5 * (na - nc), nb);
        if (rad <= threshold * Math.abs(mean)) {
            return closestPointOfCircle(px, py, mean, nd, ne, nf);
        }

        final var m1 = mean + rad;
        final var m2 = mean - rad;
        final var theta = 0.5 * Math.atan2(2.0 * nb, na - nc);
        final var cs = Math.cos(theta);
        final var sn = Math.sin(theta);

        // query point and linear term in the rotated frame
        final var q1 = cs * px + sn * py;
        final var q2 = -sn * px + cs * py;
        final var h1 = cs * nd + sn * ne;
        final var h2 = -sn * nd + cs * ne;

        final var poly = buildLambdaPolynomial(m1, m2, q1, q2, h1, h2, nf);
        final var best = new double[]{Double.NaN, Double.NaN, Double.POSITIVE_INFINITY};

        // closed form candidates of the hard case go first so that exact ties with the (less accurate) roots of the
        // polynomial in lambda are resolved in favor of the exact ones
        addHardCaseCandidates(m1, m2, q1, q2, h1, h2, nf, cs, sn, px, py, best);
        try {
            addCandidatesFromPolynomialRoots(poly, m1, m2, q1, q2, h1, h2, cs, sn, px, py,
                    new double[]{na, nb, nc, nd, ne, nf}, best);
        } catch (final NumericalException ex) {
            throw new DegenerateConicException(ex);
        }

        if (Double.isNaN(best[0])) {
            throw new DegenerateConicException();
        }

        // refine the result by projecting it onto the conic (Newton steps)
        var x = best[0];
        var y = best[1];
        for (var i = 0; i < 3; i++) {
            final var value = evaluate(na, nb, nc, nd, ne, nf, x, y);
            final var gx = 2.0 * (na * x + nb * y + nd);
            final var gy = 2.0 * (nb * x + nc * y + ne);
            final var g2 = gx * gx + gy * gy;
            if (g2 == 0.0) {
                break;
            }
            x -= value * gx / g2;
            y -= value * gy / g2;
        }

        return new double[]{x, y};
    }

    /**
     * Converts a candidate expressed in the rotated frame to the original frame,
     * optionally verifies it lies on the conic and, if it is closer to the
     * query point than the best one so far, stores it as the best candidate.
     * Package-private so that the projection of inaccurate candidates onto the conic can be tested.
     *
     * @param u1     first coordinate of the candidate in the rotated frame.
     * @param u2     second coordinate of the candidate in the rotated frame.
     * @param cs     cosine of the rotation angle.
     * @param sn     sine of the rotation angle.
     * @param px     x coordinate of the query point.
     * @param py     y coordinate of the query point.
     * @param params normalized conic parameters (a, b, c, d, e, f), used when
     *               verification is requested.
     * @param verify true to verify that the candidate lies on the conic.
     * @param best   array containing x, y and squared distance of the best
     *               candidate so far.
     */
    static void addCandidate(
            final double u1, final double u2, final double cs, final double sn, final double px, final double py,
            final double[] params, final boolean verify, final double[] best) {
        final var x = cs * u1 - sn * u2;
        final var y = sn * u1 + cs * u2;
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            return;
        }
        var cx = x;
        var cy = y;
        if (verify) {
            // Roots of the polynomial in lambda that are (almost) double are only accurate to about
            // sqrt(machine epsilon), so their residual can exceed the threshold even though the candidate is
            // close to a valid solution. Any point of the conic is a valid candidate (its distance is an upper
            // bound of the minimum and the true closest points are also candidates), hence inaccurate candidates are
            // projected onto the conic with Newton steps instead of being discarded.
            var accepted = isOnConic(params, cx, cy);
            for (var i = 0; i < MAX_PROJECTION_STEPS && !accepted; i++) {
                final var gx = 2.0 * (params[0] * cx + params[1] * cy + params[3]);
                final var gy = 2.0 * (params[1] * cx + params[2] * cy + params[4]);
                final var g2 = gx * gx + gy * gy;
                if (g2 == 0.0 || !Double.isFinite(g2)) {
                    break;
                }
                final var value = evaluate(params[0], params[1], params[2], params[3], params[4], params[5], cx, cy);
                cx -= value * gx / g2;
                cy -= value * gy / g2;
                accepted = isOnConic(params, cx, cy);
            }
            // candidates that need a large correction are not near-double roots but wrong ones
            if (!accepted || Math.hypot(cx - x, cy - y) > MAX_PROJECTION_DISPLACEMENT * (1.0 + Math.hypot(x, y))) {
                return;
            }
        }
        final var dx = cx - px;
        final var dy = cy - py;
        final var sqrDist = dx * dx + dy * dy;
        if (sqrDist < best[2]) {
            best[0] = cx;
            best[1] = cy;
            best[2] = sqrDist;
        }
    }

    /**
     * Computes inhomogeneous coordinates of the point of this conic closest to
     * provided inhomogeneous coordinates.
     * <p>
     * To make the computation independent of the size and position of the
     * conic, coordinates are first expressed in a canonical frame whose origin
     * is the center of the conic (ellipses and hyperbolas) or its vertex
     * (parabolas), and whose unit length is a characteristic length of the
     * conic (largest semi-axis or focal parameter).
     *
     * @param px        x coordinate of the query point.
     * @param py        y coordinate of the query point.
     * @param threshold relative threshold to detect degenerate conics.
     * @return array containing x and y coordinates of the closest point.
     * @throws DegenerateConicException if this conic is degenerate or has no real
     *                                  points.
     */
    private double[] computeClosestPoint(final double px, final double py, final double threshold)
            throws DegenerateConicException {
        // normalize parameters so that the conic matrix has unit Frobenius norm
        final var norm = Math.sqrt(a * a + 2.0 * b * b + c * c + 2.0 * getD() * getD() + 2.0 * getE() * getE()
                + getF() * getF());
        if (norm == 0.0 || !Double.isFinite(norm)) {
            throw new DegenerateConicException();
        }
        final var na = a / norm;
        final var nb = b / norm;
        final var nc = c / norm;
        final var nd = getD() / norm;
        final var ne = getE() / norm;
        final var nf = getF() / norm;

        final var frame = computeCanonicalFrame(na, nb, nc, nd, ne, nf, threshold);
        final var tx = frame[0];
        final var ty = frame[1];
        final var length = frame[2];

        // conic expressed in canonical coordinates x' such that x = t + length * x'
        final var length2 = length * length;
        final var ta = na * length2;
        final var tb = nb * length2;
        final var tc = nc * length2;
        final var td = length * (na * tx + nb * ty + nd);
        final var te = length * (nb * tx + nc * ty + ne);
        final var tf = evaluate(na, nb, nc, nd, ne, nf, tx, ty);
        final var params = new double[]{ta, tb, tc, td, te, tf};

        final var x = computeClosestPointInCanonicalFrame((px - tx) / length, (py - ty) / length, params,
                threshold);
        return new double[]{tx + length * x[0], ty + length * x[1]};
    }

    /**
     * Computes the origin and unit length of a canonical frame of a conic, and
     * checks that the conic is not degenerate and has real points.
     * For ellipses and hyperbolas the origin is the center of the conic and the
     * unit length its largest semi-axis. For parabolas the origin is the vertex
     * and the unit length the focal parameter. Degeneracy is detected with
     * relative tests (cancellation of the terms evaluating the conic at its
     * center, or vanishing linear term along the axis of a parabola), so that it
     * does not depend on the size or position of the conic.
     *
     * @param na        normalized conic parameter a.
     * @param nb        normalized conic parameter b.
     * @param nc        normalized conic parameter c.
     * @param nd        normalized conic parameter d.
     * @param ne        normalized conic parameter e.
     * @param nf        normalized conic parameter f.
     * @param threshold relative threshold to detect degenerate conics.
     * @return array containing x and y coordinates of the origin and the unit
     * length of the canonical frame.
     * @throws DegenerateConicException if conic is degenerate or has no real
     *                                  points.
     */
    private static double[] computeCanonicalFrame(
            final double na, final double nb, final double nc, final double nd, final double ne, final double nf,
            final double threshold) throws DegenerateConicException {
        final var mean = 0.5 * (na + nc);
        final var rad = Math.hypot(0.5 * (na - nc), nb);
        final var m1 = mean + rad;
        final var m2 = mean - rad;
        final var mBig = Math.max(Math.abs(m1), Math.abs(m2));
        final var mSmall = Math.min(Math.abs(m1), Math.abs(m2));
        if (mBig == 0.0) {
            // no quadratic terms: a line or no points at all
            throw new DegenerateConicException();
        }

        final double tx;
        final double ty;
        final double length;
        if (mSmall > PARABOLA_THRESHOLD * mBig) {
            // ellipse or hyperbola: origin at center t = -A^-1 * g
            final var det2 = na * nc - nb * nb;
            tx = (nb * ne - nc * nd) / det2;
            ty = (nb * nd - na * ne) / det2;

            // value of the conic equation at its center: f + g't
            final var gt = nd * tx + ne * ty;
            final var k = nf + gt;
            if (Math.abs(k) <= threshold * Math.max(Math.abs(nf), Math.abs(gt))) {
                // a point or a pair of intersecting lines
                throw new DegenerateConicException();
            }
            if (det2 > 0.0 && k * (na + nc) > 0.0) {
                // imaginary ellipse
                throw new DegenerateConicException();
            }
            length = Math.sqrt(Math.abs(k) / mSmall);
        } else {
            // parabola: origin at vertex
            final var theta = 0.5 * Math.atan2(2.0 * nb, na - nc);
            final var cs = Math.cos(theta);
            final var sn = Math.sin(theta);
            // (cs, sn) is the eigenvector of m1 and (-sn, cs) the one of m2
            final var bigFirst = Math.abs(m1) >= Math.abs(m2);
            final var mb = bigFirst ? m1 : m2;
            final var bx = bigFirst ? cs : -sn;
            final var by = bigFirst ? sn : cs;
            final var sx = bigFirst ? -sn : cs;
            final var sy = bigFirst ? cs : sn;
            final var hb = bx * nd + by * ne;
            final var hs = sx * nd + sy * ne;
            if (Math.abs(hs) <= threshold * Math.hypot(nd, ne)) {
                // a pair of parallel lines, a single line or no points at all
                throw new DegenerateConicException();
            }
            final var ub = -hb / mb;
            final var us = (hb * hb / mb - nf) / (2.0 * hs);
            tx = ub * bx + us * sx;
            ty = ub * by + us * sy;
            length = Math.abs(hs / mb);
        }

        if (!Double.isFinite(tx) || !Double.isFinite(ty) || !Double.isFinite(length) || length == 0.0) {
            throw new DegenerateConicException();
        }
        return new double[]{tx, ty, length};
    }

    /**
     * Computes closest point of a circle in closed form.
     *
     * @param px   x coordinate of the query point.
     * @param py   y coordinate of the query point.
     * @param mean value of a (and c) parameters of the circle.
     * @param d    normalized d parameter.
     * @param e    normalized e parameter.
     * @param f    normalized f parameter.
     * @return closest point.
     */
    private static double[] closestPointOfCircle(
            final double px, final double py, final double mean, final double d, final double e, final double f) {
        final var cx = -d / mean;
        final var cy = -e / mean;
        final var radius = Math.sqrt((d * d + e * e) / (mean * mean) - f / mean);
        final var dx = px - cx;
        final var dy = py - cy;
        final var dist = Math.hypot(dx, dy);
        if (dist <= Math.ulp(radius) * 4.0 || dist == 0.0) {
            // query point is the center: any point is equally close
            return new double[]{cx + radius, cy};
        }
        final var s = radius / dist;
        return new double[]{cx + dx * s, cy + dy * s};
    }

    /**
     * Builds the polynomial in lambda (ascending order of powers) whose roots
     * are the Lagrange multipliers of the stationary points.
     *
     * @param m1 first eigenvalue of A.
     * @param m2 second eigenvalue of A.
     * @param q1 first coordinate of the query point in the rotated frame.
     * @param q2 second coordinate of the query point in the rotated frame.
     * @param h1 first coordinate of the linear term in the rotated frame.
     * @param h2 second coordinate of the linear term in the rotated frame.
     * @param f  conic parameter f.
     * @return polynomial coefficients (5 values, ascending powers).
     */
    private static double[] buildLambdaPolynomial(
            final double m1, final double m2, final double q1, final double q2, final double h1, final double h2,
            final double f) {
        final var p1 = new double[]{q1, -h1};
        final var p2 = new double[]{q2, -h2};
        final var d1 = new double[]{1.0, m1};
        final var d2 = new double[]{1.0, m2};

        final var d1Sqr = multiply(d1, d1);
        final var d2Sqr = multiply(d2, d2);

        final var p1Sqr = multiply(p1, p1);
        final var p1d1 = multiply(p1, d1);
        final var p2Sqr = multiply(p2, p2);
        final var p2d2 = multiply(p2, d2);

        final var inner1 = new double[3];
        final var inner2 = new double[3];
        for (var i = 0; i < 3; i++) {
            inner1[i] = m1 * p1Sqr[i] + 2.0 * h1 * p1d1[i];
            inner2[i] = m2 * p2Sqr[i] + 2.0 * h2 * p2d2[i];
        }

        final var t1 = multiply(inner1, d2Sqr);
        final var t2 = multiply(inner2, d1Sqr);
        final var t3 = multiply(d1Sqr, d2Sqr);

        final var result = new double[5];
        for (var i = 0; i < 5; i++) {
            result[i] = t1[i] + t2[i] + f * t3[i];
        }
        return result;
    }

    /**
     * Multiplies two polynomials (ascending order of powers).
     *
     * @param u first polynomial.
     * @param v second polynomial.
     * @return product polynomial.
     */
    private static double[] multiply(final double[] u, final double[] v) {
        final var result = new double[u.length + v.length - 1];
        for (var i = 0; i < u.length; i++) {
            for (var j = 0; j < v.length; j++) {
                result[i + j] += u[i] * v[j];
            }
        }
        return result;
    }

    /**
     * Evaluates a polynomial (ascending order of powers) and its derivative.
     *
     * @param poly   polynomial coefficients.
     * @param lambda value where polynomial is evaluated.
     * @return array containing the value and the derivative.
     */
    private static double[] evaluatePolynomial(final double[] poly, final double lambda) {
        var value = 0.0;
        var derivative = 0.0;
        for (var i = poly.length - 1; i >= 0; i--) {
            derivative = derivative * lambda + value;
            value = value * lambda + poly[i];
        }
        return new double[]{value, derivative};
    }

    /**
     * Finds real roots of the polynomial in lambda and adds the resulting
     * candidates to the best result found so far.
     *
     * @param poly   polynomial coefficients in lambda (ascending powers).
     * @param m1     first eigenvalue of A.
     * @param m2     second eigenvalue of A.
     * @param q1     first coordinate of the query point in the rotated frame.
     * @param q2     second coordinate of the query point in the rotated frame.
     * @param h1     first coordinate of the linear term in the rotated frame.
     * @param h2     second coordinate of the linear term in the rotated frame.
     * @param cs     cosine of the rotation angle.
     * @param sn     sine of the rotation angle.
     * @param px     x coordinate of the query point.
     * @param py     y coordinate of the query point.
     * @param params normalized conic parameters (a, b, c, d, e, f).
     * @param best   array containing x, y and squared distance of the best
     *               candidate so far.
     * @throws NumericalException if roots cannot be estimated.
     */
    private static void addCandidatesFromPolynomialRoots(
            final double[] poly, final double m1, final double m2, final double q1, final double q2,
            final double h1, final double h2, final double cs, final double sn, final double px, final double py,
            final double[] params, final double[] best) throws NumericalException {
        var maxCoeff = 0.0;
        for (final var coeff : poly) {
            maxCoeff = Math.max(maxCoeff, Math.abs(coeff));
        }
        var length = poly.length;
        while (length > 1 && Math.abs(poly[length - 1]) <= 1e-14 * maxCoeff) {
            length--;
        }
        if (length < 2) {
            return;
        }

        final var trimmed = Arrays.copyOf(poly, length);
        for (final var root : estimateRoots(trimmed, maxCoeff)) {
            final var estimated = root.getReal();
            if (Math.abs(root.getImaginary()) > 1e-6 * Math.max(1.0, Math.abs(estimated))) {
                continue;
            }

            final var lambda = polishRoot(trimmed, estimated);

            final var den1 = 1.0 + lambda * m1;
            final var den2 = 1.0 + lambda * m2;
            if (Math.abs(den1) < POLE_THRESHOLD || Math.abs(den2) < POLE_THRESHOLD) {
                // handled by hard case
                continue;
            }

            final var u1 = (q1 - lambda * h1) / den1;
            final var u2 = (q2 - lambda * h2) / den2;
            addCandidate(u1, u2, cs, sn, px, py, params, true, best);
        }
    }

    /**
     * Estimates the roots of a polynomial (ascending order of powers) with
     * {@link LaguerrePolynomialRootsEstimator}.
     * Laguerre's method occasionally fails to converge for well-conditioned
     * polynomials (the same polynomial with reversed coefficients converges),
     * so when it fails the roots are computed again from the reversed
     * polynomial, whose roots are the inverses of the original ones. Roots equal
     * to zero (vanishing low order coefficients) are not found by the reversed
     * polynomial and are added explicitly.
     *
     * @param poly     polynomial coefficients (ascending powers, at least 2).
     * @param maxCoeff largest absolute value of the polynomial coefficients.
     * @return roots of the polynomial.
     * @throws NumericalException if roots cannot be estimated.
     */
    private static Complex[] estimateRoots(final double[] poly, final double maxCoeff) throws NumericalException {
        try {
            return estimateRootsDirectly(poly);
        } catch (final RootEstimationException ex) {
            // number of zero roots
            var zeros = 0;
            while (zeros < poly.length - 1 && Math.abs(poly[zeros]) <= 1e-14 * maxCoeff) {
                zeros++;
            }

            final var reducedLength = poly.length - zeros;
            final var result = new Complex[poly.length - 1];
            Arrays.fill(result, new Complex());
            if (reducedLength >= 2) {
                final var reversed = new double[reducedLength];
                for (var i = 0; i < reducedLength; i++) {
                    reversed[i] = poly[poly.length - 1 - i];
                }
                final var inverses = estimateRootsDirectly(reversed);
                for (var i = 0; i < inverses.length; i++) {
                    final var re = inverses[i].getReal();
                    final var im = inverses[i].getImaginary();
                    final var mod2 = re * re + im * im;
                    result[i] = new Complex(re / mod2, -im / mod2);
                }
            }
            return result;
        }
    }

    /**
     * Estimates the roots of a polynomial (ascending order of powers) using
     * Laguerre's method.
     *
     * @param poly polynomial coefficients (ascending powers, at least 2).
     * @return roots of the polynomial.
     * @throws NumericalException if roots cannot be estimated.
     */
    private static Complex[] estimateRootsDirectly(final double[] poly) throws NumericalException {
        final var complexPoly = new Complex[poly.length];
        for (var i = 0; i < poly.length; i++) {
            complexPoly[i] = new Complex(poly[i]);
        }
        final var estimator = new LaguerrePolynomialRootsEstimator(complexPoly);
        estimator.estimate();
        return estimator.getRoots();
    }

    /**
     * Adds candidates for the hard case, where the multiplier is the inverse of
     * an eigenvalue of A (negated) and the corresponding component of the right
     * hand side vanishes, so that such component is not determined by the
     * stationarity condition.
     *
     * @param m1   first eigenvalue of A.
     * @param m2   second eigenvalue of A.
     * @param q1   first coordinate of the query point in the rotated frame.
     * @param q2   second coordinate of the query point in the rotated frame.
     * @param h1   first coordinate of the linear term in the rotated frame.
     * @param h2   second coordinate of the linear term in the rotated frame.
     * @param f    conic parameter f.
     * @param cs   cosine of the rotation angle.
     * @param sn   sine of the rotation angle.
     * @param px   x coordinate of the query point.
     * @param py   y coordinate of the query point.
     * @param best array containing x, y and squared distance of the best
     *             candidate so far.
     */
    private static void addHardCaseCandidates(
            final double m1, final double m2, final double q1, final double q2, final double h1, final double h2,
            final double f, final double cs, final double sn, final double px, final double py,
            final double[] best) {
        for (var k = 0; k < 2; k++) {
            final var mi = k == 0 ? m1 : m2;
            final var mj = k == 0 ? m2 : m1;
            final var qi = k == 0 ? q1 : q2;
            final var qj = k == 0 ? q2 : q1;
            final var hi = k == 0 ? h1 : h2;
            final var hj = k == 0 ? h2 : h1;
            if (Math.abs(mi) <= POLE_THRESHOLD) {
                continue;
            }

            final var lambda = -1.0 / mi;
            final var pi = qi - lambda * hi;
            // the canonical frame has approximately unit size, so 1.0 is added to avoid a vanishing scale when both
            // the query point and the linear term are (almost) null
            final var scale = 1.0 + Math.hypot(q1, q2) + Math.abs(lambda) * Math.hypot(h1, h2);
            if (Math.abs(pi) > HARD_CASE_THRESHOLD * scale) {
                continue;
            }

            final var denJ = 1.0 + lambda * mj;
            if (Math.abs(denJ) < POLE_THRESHOLD) {
                continue;
            }

            final var uj = (qj - lambda * hj) / denJ;
            final var constant = mj * uj * uj + 2.0 * hj * uj + f;
            final var disc = hi * hi - mi * constant;
            if (disc < 0.0) {
                continue;
            }

            final var sqrtDisc = Math.sqrt(disc);
            final var ui1 = (-hi + sqrtDisc) / mi;
            final var ui2 = (-hi - sqrtDisc) / mi;
            if (k == 0) {
                addCandidate(ui1, uj, cs, sn, px, py, null, false, best);
                addCandidate(ui2, uj, cs, sn, px, py, null, false, best);
            } else {
                addCandidate(uj, ui1, cs, sn, px, py, null, false, best);
                addCandidate(uj, ui2, cs, sn, px, py, null, false, best);
            }
        }
    }

    /**
     * Checks whether a point satisfies the conic equation up to the relative residual threshold.
     *
     * @param params normalized conic parameters (a, b, c, d, e, f).
     * @param x      x coordinate.
     * @param y      y coordinate.
     * @return true if the point lies on the conic, false otherwise.
     */
    private static boolean isOnConic(final double[] params, final double x, final double y) {
        final var value = evaluate(params[0], params[1], params[2], params[3], params[4], params[5], x, y);
        return Math.abs(value) <= RESIDUAL_THRESHOLD * (1.0 + x * x + y * y);
    }

    /**
     * Evaluates conic equation at provided inhomogeneous coordinates.
     *
     * @param a conic parameter a.
     * @param b conic parameter b.
     * @param c conic parameter c.
     * @param d conic parameter d.
     * @param e conic parameter e.
     * @param f conic parameter f.
     * @param x x coordinate.
     * @param y y coordinate.
     * @return value of the conic equation.
     */
    private static double evaluate(
            final double a, final double b, final double c, final double d, final double e, final double f,
            final double x, final double y) {
        return a * x * x + 2.0 * b * x * y + c * y * y + 2.0 * d * x + 2.0 * e * y + f;
    }

    /**
     * Computes the intersections of provided line with this conic as
     * homogeneous coordinates (see
     * {@link #intersections(Line2D, Point2D, Point2D, double)}).
     * Neither this conic nor provided line are modified.
     *
     * @param line      line to be intersected with this conic.
     * @param threshold non-negative threshold relative to the scale of the
     *                  quadratic equation.
     * @return array with one (tangent) or two (secant) points, each one
     * containing homogeneous coordinates (x, y, w) of unit norm.
     * @throws NoIntersectionException if the line does not meet this conic or
     *                                 is contained in it.
     */
    private double[][] computeLineIntersections(final Line2D line, final double threshold)
            throws NoIntersectionException {
        try {
            // line normalized on a clone (reusing Line2D's own normalize(), including its
            // precision guard), so provided line is not modified
            final var normalizedLine = new Line2D(line.getA(), line.getB(), line.getC());
            normalizedLine.normalize();
            if (!normalizedLine.isNormalized()) {
                throw new NoIntersectionException("Line parameters are not valid");
            }
            final var l = new double[]{normalizedLine.getA(), normalizedLine.getB(), normalizedLine.getC()};

            // conic scaled to unit Frobenius norm (only used to assess thresholds); asMatrix()
            // builds a new matrix, so this conic is not modified either
            final var conicNorm = Utils.normF(asMatrix());
            if (conicNorm <= 0.0 || !Double.isFinite(conicNorm)) {
                throw new NoIntersectionException("Conic parameters are not valid");
            }
            final var params = new double[]{getA(), getB(), getC(), getD(), getE(), getF()};

            // orthonormal basis p1, p2 of the null-space of the line: p1 is the normalized
            // cross product of the line and the coordinate axis that is less aligned with it
            // (for numerical conditioning), p2 is the cross product of the line and p1
            final double[] axis;
            final var absA = Math.abs(l[0]);
            final var absB = Math.abs(l[1]);
            final var absC = Math.abs(l[2]);
            if (absA <= absB && absA <= absC) {
                axis = new double[]{1.0, 0.0, 0.0};
            } else if (absB <= absC) {
                axis = new double[]{0.0, 1.0, 0.0};
            } else {
                axis = new double[]{0.0, 0.0, 1.0};
            }

            final var p1 = Utils.crossProduct(l, axis);
            final var p1Norm = Utils.normF(p1);
            p1[0] /= p1Norm;
            p1[1] /= p1Norm;
            p1[2] /= p1Norm;
            final var p2 = Utils.crossProduct(l, p1);

            // coefficients of the homogeneous quadratic s^2 * s11 + 2 * s * t * s12 + t^2 * s22 = 0,
            // where sij = pi' * C * pj / conicNorm. Because pi are unit vectors, |sij| <= 1
            final var s11 = bilinear(params, p1, p1) / conicNorm;
            final var s12 = bilinear(params, p1, p2) / conicNorm;
            final var s22 = bilinear(params, p2, p2) / conicNorm;

            final var scale = Math.max(Math.abs(s11), Math.max(Math.abs(s12), Math.abs(s22)));
            final var discriminant = s12 * s12 - s11 * s22;
            if (Double.isNaN(discriminant)) {
                throw new NoIntersectionException("Line or conic parameters are not valid");
            }
            final var tolerance = threshold * scale * scale;
            if (discriminant < -tolerance) {
                // complex roots: the line does not meet the conic
                throw new NoIntersectionException("Line does not intersect the conic");
            }

            if (discriminant <= tolerance) {
                // the quadratic restricted to the line is singular (rank <= 1). This branch is
                // only reached once the discriminant itself is within tolerance, so it can never
                // override a robustly secant classification regardless of how small s11, s12 or
                // s22 individually are. Within it, distinguish a genuine tangency (rank 1, one
                // nonzero eigenvalue) from the line being contained in a degenerate conic (rank 0,
                // i.e. s11, s12 and s22 all zero): that happens exactly when the trace s11 + s22
                // (the surviving eigenvalue once the other one vanishes with the discriminant) is
                // also zero up to the same threshold.
                final var trace = s11 + s22;
                if (Math.abs(trace) <= threshold) {
                    throw new NoIntersectionException("Line is contained in the conic");
                }
                // double root (tangent line). Roots are (s, t) = (-s12, s11) or (-s22, s12);
                // choose the better conditioned one
                if (Math.abs(s11) >= Math.abs(s22)) {
                    return new double[][]{toPoint(p1, p2, -s12, s11)};
                } else {
                    return new double[][]{toPoint(p1, p2, -s22, s12)};
                }
            }

            // two distinct real roots. Numerically stable solution that avoids
            // cancellation: w has the same sign as s12 and roots are
            // (s, t) = (-w, s11) and (-s22, w)
            final var sqrtDiscriminant = Math.sqrt(discriminant);
            final var w = s12 >= 0.0 ? s12 + sqrtDiscriminant : s12 - sqrtDiscriminant;
            return new double[][]{toPoint(p1, p2, -w, s11), toPoint(p1, p2, -s22, w)};
        } catch (final AlgebraException e) {
            // line or conic parameters are numerically unstable
            throw new NoIntersectionException(e);
        }
    }

    /**
     * Computes the bilinear form u' * C * v for a conic with provided parameters.
     *
     * @param params conic parameters (a, b, c, d, e, f).
     * @param u      first vector (3 homogeneous coordinates).
     * @param v      second vector (3 homogeneous coordinates).
     * @return value of the bilinear form.
     */
    private static double bilinear(final double[] params, final double[] u, final double[] v) {
        final var pa = params[0];
        final var pb = params[1];
        final var pc = params[2];
        final var pd = params[3];
        final var pe = params[4];
        final var pf = params[5];
        return u[0] * (pa * v[0] + pb * v[1] + pd * v[2])
                + u[1] * (pb * v[0] + pc * v[1] + pe * v[2])
                + u[2] * (pd * v[0] + pe * v[1] + pf * v[2]);
    }

    /**
     * Computes the homogeneous point s * p1 + t * p2 normalized to unit norm.
     *
     * @param p1 first basis vector.
     * @param p2 second basis vector.
     * @param s  coefficient of the first basis vector.
     * @param t  coefficient of the second basis vector.
     * @return homogeneous coordinates of the point.
     */
    private static double[] toPoint(final double[] p1, final double[] p2, final double s, final double t) {
        final var norm = Math.hypot(s, t);
        final var sn = s / norm;
        final var tn = t / norm;
        return new double[]{
            sn * p1[0] + tn * p2[0],
            sn * p1[1] + tn * p2[1],
            sn * p1[2] + tn * p2[2]
        };
    }
}
