/*
 * @file
 * This file contains implementation of
 * com.irurueta.geometry.Transformation2D
 *
 * @author Alberto Irurueta (alberto@irurueta.com)
 * @date October 25, 2012
 */
package com.irurueta.geometry;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;

import java.util.ArrayList;
import java.util.List;

/**
 * This class performs transformations on 2D space.
 * Transformations can be applied to any 2D geometric figure.
 * <p>
 * Transformations of the 2D space are organized in the hierarchy of projective, affine, metric (similarity)
 * and Euclidean transformations, each one preserving more invariants than the previous one, see Hartley and
 * Zisserman, Multiple View Geometry in Computer Vision, 2nd ed., Cambridge University Press, 2003, section
 * 2.4 (hierarchy of 2D transformations and its invariants). The mathematical details are explained in the
 * documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/transformations.html">Transformations</a>.
 * <p>
 * Conversions follow the hierarchy Euclidean &rarr; Metric &rarr; Affine &rarr; Projective:
 * <ul>
 *     <li>{@link EuclideanTransformation2D}: {@code toMetric}, {@code toAffine} and {@code toProjective}
 *     (upward, with optional result instance), and {@code fromMatrix} / {@code isValidMatrix} to recover
 *     rotation and translation from a matrix.</li>
 *     <li>{@link MetricTransformation2D}: the same upward conversions taking the scale into account,
 *     {@code fromMatrix} recovering scale, rotation and translation, and downward {@code isEuclidean} /
 *     {@code toEuclidean}.</li>
 *     <li>{@link AffineTransformation2D}: {@code toProjective}, {@code fromMatrix} and downward
 *     {@code isMetric} / {@code toMetric} / {@code isEuclidean} / {@code toEuclidean}.</li>
 *     <li>{@link ProjectiveTransformation2D}: {@code fromMatrix} and downward {@code isAffine} /
 *     {@code toAffine} / {@code isMetric} / {@code toMetric} / {@code isEuclidean} /
 *     {@code toEuclidean}.</li>
 * </ul>
 * Downward conversions fail with {@link InvalidTransformationMatrixException} when the internal state does not
 * match the simpler transformation.
 */
public abstract class Transformation2D implements Copyable<Transformation2D> {

    /**
     * Empty constructor.
     */
    protected Transformation2D() {
    }

    /**
     * Copies the state of this transformation into provided transformation. It is equivalent to
     * {@code result.copyFrom(this)}.
     *
     * @param result transformation where the copy is stored.
     * @throws NullPointerException     if {@code result} is {@code null}.
     * @throws IllegalArgumentException if {@code result} is not of the same concrete class as this
     *                                  transformation ({@code result} is left unmodified).
     */
    @Override
    public void copyTo(final Transformation2D result) {
        result.copyFrom(this);
    }

    /**
     * Transforms provided point using this transformation.
     *
     * @param inputPoint point to be transformed.
     * @return transformed point.
     */
    public Point2D transformAndReturnNew(final Point2D inputPoint) {
        final var outputPoint = Point2D.create();
        transform(inputPoint, outputPoint);
        return outputPoint;
    }

    /**
     * Transforms a conic using this transformation and returns a new one.
     *
     * @param inputConic conic to be transformed.
     * @return transformed conic.
     * @throws NonSymmetricMatrixException raised if due to numerical precision
     *                                     the resulting output conic matrix is not considered to be symmetric.
     * @throws AlgebraException            raised if transform cannot be computed because of
     *                                     numerical instabilities.
     */
    public Conic transformAndReturnNew(final Conic inputConic) throws NonSymmetricMatrixException, AlgebraException {
        final var outputConic = new Conic();
        transform(inputConic, outputConic);
        return outputConic;
    }

    /**
     * Transforms a dual conic using this transformation and returns a new one.
     *
     * @param inputDualConic dual conic to be transformed.
     * @return transformed dual conic.
     * @throws NonSymmetricMatrixException raised if due to numerical precision
     *                                     the resulting output conic matrix is not considered to be symmetric.
     * @throws AlgebraException            raised if transform cannot be computed because
     *                                     of numerical instabilities.
     */
    public DualConic transformAndReturnNew(final DualConic inputDualConic) throws NonSymmetricMatrixException,
            AlgebraException {
        final var outputDualConic = new DualConic();
        transform(inputDualConic, outputDualConic);
        return outputDualConic;
    }

    /**
     * Transforms provided line using this transformation and returns a new one.
     *
     * @param inputLine line to be transformed.
     * @return transformed line.
     * @throws AlgebraException raised if transform cannot be computed because
     *                          of numerical instabilities.
     */
    public Line2D transformAndReturnNew(final Line2D inputLine) throws AlgebraException {
        final var outputLine = new Line2D();
        transform(inputLine, outputLine);
        return outputLine;
    }

    /**
     * Transforms provided polygon using this transformation and returns a new
     * one.
     *
     * @param inputPolygon polygon to be transformed.
     * @return Transformed polygon.
     */
    public Polygon2D transformAndReturnNew(final Polygon2D inputPolygon) {
        final var outVertices = transformPointsAndReturnNew(inputPolygon.getVertices());
        try {
            return new Polygon2D(outVertices);
        } catch (final NotEnoughVerticesException ignore) {
            // this will never happen because all existing polygons have enough
            // vertices
            return null;
        }
    }

    /**
     * Transforms provided triangle using this transformation and returns a new
     * one.
     *
     * @param inputTriangle triangle to be transformed.
     * @return transformed triangle.
     */
    public Triangle2D transformAndReturnNew(final Triangle2D inputTriangle) {
        final var vertex1 = transformAndReturnNew(inputTriangle.getVertex1());
        final var vertex2 = transformAndReturnNew(inputTriangle.getVertex2());
        final var vertex3 = transformAndReturnNew(inputTriangle.getVertex3());
        return new Triangle2D(vertex1, vertex2, vertex3);
    }

    /**
     * Transforms and updates provided point.
     *
     * @param point point to be transformed and updated.
     */
    public void transform(final Point2D point) {
        transform(point, point);
    }

    /**
     * Transforms input point using this transformation and stores the result in
     * provided output points.
     *
     * @param inputPoint  point to be transformed.
     * @param outputPoint instance where transformed point data will be stored.
     */
    public abstract void transform(Point2D inputPoint, Point2D outputPoint);

    /**
     * Transforms and updates provided conic.
     *
     * @param conic conic to be transformed.
     * @throws NonSymmetricMatrixException raised if due to numerical precision
     *                                     the resulting conic matrix is not considered to be symmetric.
     * @throws AlgebraException            raised if transform cannot be computed because of
     *                                     numerical instabilities.
     */
    public void transform(final Conic conic) throws NonSymmetricMatrixException, AlgebraException {
        transform(conic, conic);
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
     * @throws AlgebraException            raised if transform cannot be computed because of
     *                                     numerical instabilities.
     */
    public abstract void transform(Conic inputConic, Conic outputConic) throws NonSymmetricMatrixException,
            AlgebraException;

    /**
     * Transforms and updates a dual conic using this transformation.
     *
     * @param dualConic dual conic to be transformed.
     * @throws NonSymmetricMatrixException raised if due to numerical precision
     *                                     the resulting conic matrix is not considered to be symmetric.
     * @throws AlgebraException            raised if transform cannot be computed because
     *                                     of numerical instabilities.
     */
    public void transform(final DualConic dualConic) throws NonSymmetricMatrixException, AlgebraException {
        transform(dualConic, dualConic);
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
     * @throws AlgebraException            Raised if transform cannot be computed because
     *                                     of numerical instabilities.
     */
    public abstract void transform(DualConic inputDualConic, DualConic outputDualConic)
            throws NonSymmetricMatrixException, AlgebraException;

    /**
     * Transforms and updates provided line using this transformation.
     *
     * @param line line to be transformed and updated.
     * @throws AlgebraException if transform cannot be computed because of
     *                          numerical instabilities.
     */
    public void transform(final Line2D line) throws AlgebraException {
        transform(line, line);
    }

    /**
     * Transforms provided input line using this transformation and stores the
     * result into provided output line instance.
     *
     * @param inputLine  line to be transformed.
     * @param outputLine instance where data of transformed line will be stored.
     * @throws AlgebraException Raised if transform cannot be computed because
     *                          of numerical instabilities.
     */
    public abstract void transform(Line2D inputLine, Line2D outputLine) throws AlgebraException;

    /**
     * Transforms and updates provided polygon using this transformation.
     *
     * @param polygon polygon to be transformed.
     */
    public void transform(final Polygon2D polygon) {
        transformAndOverwritePoints(polygon.getVertices());
    }

    /**
     * Transforms provided input polygon using this transformation and stores
     * the result into provided output polygon instance.
     *
     * @param inputPolygon  polygon to be transformed.
     * @param outputPolygon instance where transformed polygon data will be
     *                      stored.
     */
    public void transform(final Polygon2D inputPolygon, final Polygon2D outputPolygon) {
        try {
            outputPolygon.setVertices(transformPointsAndReturnNew(inputPolygon.getVertices()));
        } catch (final NotEnoughVerticesException ignore) {
            // this will never happen because all existing polygons have enough
            // vertices
        }
    }

    /**
     * Transforms and updates provided input triangle using this transformation.
     *
     * @param triangle triangle to be transformed.
     */
    public void transform(final Triangle2D triangle) {
        transform(triangle, triangle);
    }

    /**
     * Transforms provided input triangle using this transformation and stores
     * the result into provided output triangle instance.
     *
     * @param inputTriangle  triangle to be transformed.
     * @param outputTriangle instance where transformed triangle data will be
     *                       stored
     */
    public void transform(final Triangle2D inputTriangle, final Triangle2D outputTriangle) {
        outputTriangle.setVertex1(transformAndReturnNew(inputTriangle.getVertex1()));
        outputTriangle.setVertex2(transformAndReturnNew(inputTriangle.getVertex2()));
        outputTriangle.setVertex3(transformAndReturnNew(inputTriangle.getVertex3()));
    }

    /**
     * Transforms provided list of points using this transformation and returns
     * a new one.
     *
     * @param inputPoints points to be transformed.
     * @return transformed points.
     */
    public List<Point2D> transformPointsAndReturnNew(final List<Point2D> inputPoints) {
        final var outputPoints = new ArrayList<Point2D>(inputPoints.size());
        transformPoints(inputPoints, outputPoints);
        return outputPoints;
    }

    /**
     * Transforms provided list of points using this transformation and stores
     * the result in provided output list of points.
     * Notice that any previous content in output list will be removed when
     * calling this method.
     *
     * @param inputPoints  points to be transformed.
     * @param outputPoints transformed points.
     */
    public void transformPoints(final List<Point2D> inputPoints, final List<Point2D> outputPoints) {

        outputPoints.clear();
        for (final var point : inputPoints) {
            outputPoints.add(transformAndReturnNew(point));
        }
    }

    /**
     * Transforms provided list of points using this transformation and
     * overwriting their previous values.
     *
     * @param points points to be transformed and overwritten.
     */
    public void transformAndOverwritePoints(final List<Point2D> points) {
        for (final var point : points) {
            transform(point, point);
        }
    }

    /**
     * Transforms provided list of lines using this transformation and returns
     * a new one.
     *
     * @param inputLines lines to be transformed.
     * @return transformed lines.
     * @throws AlgebraException raised if transform cannot be computed because
     *                          of numerical instabilities.
     */
    public List<Line2D> transformLinesAndReturnNew(final List<Line2D> inputLines) throws AlgebraException {
        final var outputLines = new ArrayList<Line2D>(inputLines.size());
        transformLines(inputLines, outputLines);
        return outputLines;
    }

    /**
     * Transforms provided list of lines using this transformation and stores
     * the result in provided output list of lines.
     * Notice that any previous content in output list will be removed when
     * calling this method.
     *
     * @param inputLines  lines to be transformed.
     * @param outputLines transformed lines.
     * @throws AlgebraException raised if transform cannot be computed because
     *                          of numerical instabilities.
     */
    public void transformLines(final List<Line2D> inputLines, final List<Line2D> outputLines) throws AlgebraException {
        outputLines.clear();
        for (final var line : inputLines) {
            outputLines.add(transformAndReturnNew(line));
        }
    }

    /**
     * Transforms provided list of lines using this transformation and
     * overwriting their previous values.
     *
     * @param lines lines to be transformed and overwritten.
     * @throws AlgebraException raised if transform cannot be computed because
     *                          of numerical instabilities.
     */
    public void transformAndOverwriteLines(final List<Line2D> lines) throws AlgebraException {
        for (final var line : lines) {
            transform(line, line);
        }
    }

    /**
     * Represents this transformation as a 3x3 matrix.
     * A point can be transformed as T * p, where T is the transformation matrix
     * and p is a point expressed as an homogeneous vector.
     *
     * @return This transformation in matrix form.
     */
    public abstract Matrix asMatrix();

    /**
     * Represents this transformation as a 3x3 matrix and stores the result in
     * provided instance.
     *
     * @param m Instance where transformation matrix will be stored.
     * @throws IllegalArgumentException Raised if provided instance is not a 3x3
     *                                  matrix.
     */
    public abstract void asMatrix(Matrix m);
}
