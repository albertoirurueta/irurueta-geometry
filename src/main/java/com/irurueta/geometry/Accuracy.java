/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.NonSymmetricPositiveDefiniteMatrixException;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.statistics.ChiSqDist;
import com.irurueta.statistics.MaxIterationsExceededException;

import java.io.IOException;
import java.io.InvalidObjectException;
import java.io.ObjectInputStream;
import java.io.Serial;
import java.io.Serializable;

/**
 * Base class representing the confidence of provided accuracy from a covariance matrix
 * expressed in the distance unit of such matrix.
 * This class contains utility methods to convert covariance matrices into geometric figures
 * with the requested confidence.
 * <p>
 * The confidence is the probability that the true value of a zero-mean Gaussian distribution of
 * {@code n} dimensions (2 for 2D, 3 for 3D) lies inside the ellipse or ellipsoid obtained by scaling the
 * semi-axes given by the covariance matrix by the standard deviation factor {@code k}. Such probability is
 * the cumulative chi-square distribution with {@code n} degrees of freedom evaluated at {@code k^2}, that is
 * {@code F(k^2; n)}. Consequently, the same factor yields a different confidence depending on the number of
 * dimensions: a factor of 2.0 is 86.47% in 2D and 73.85% in 3D (the well-known 95.44% only holds per axis
 * in 1D). A confidence of 95% requires a factor of approximately 2.448 in 2D and 2.795 in 3D.
 * <p>
 * Setters throw {@link IllegalArgumentException} if the chi-square distribution cannot be computed due to
 * numerically unstable input.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and used from a single thread
 * for performance reasons.
 */
public abstract class Accuracy implements Serializable {

    /**
     * Default standard deviation factor to account for a given accuracy confidence.
     * A factor of 2.0 means that accuracy is drawn as an ellipse (2D) or ellipsoid (3D) whose
     * semi-axes are two times the standard deviations. Assuming a Gaussian distribution, the
     * resulting default confidence is the chi-square cumulative probability {@code F(4.0; n)}, which
     * is 86.47% in 2D and 73.85% in 3D (not 95.44%, which only holds per axis in 1D).
     */
    private static final double DEFAULT_STANDARD_DEVIATION_FACTOR = 2.0;

    /**
     * Maximum difference allowed, when deserializing, between the stored confidence and the confidence
     * obtained from the stored standard deviation factor. Instances serialized by versions prior to the
     * chi-square conversion store the confidence of the one-dimensional normal distribution (e.g. 95.44% for
     * a factor of 2.0), which differs from the chi-square confidence by far more than this tolerance, while
     * instances serialized by this version only differ by the numerical precision of the inverse chi-square
     * distribution.
     */
    private static final double CONFIDENCE_CONSISTENCY_TOLERANCE = 1e-6;

    /**
     * Standard deviation factor to account for a given accuracy confidence.
     * Accuracy of a point or measure is drawn as a geometric figure (either an ellipse in 2D or an
     * ellipsoid in 3D) whose semi-axes are scaled by this factor. Assuming a Gaussian distribution,
     * the confidence is {@code F(factor^2; n)}, where {@code F} is the chi-square cumulative distribution
     * and {@code n} the number of dimensions.
     */
    protected double standardDeviationFactor = DEFAULT_STANDARD_DEVIATION_FACTOR;

    /**
     * Confidence of provided accuracy of a point, that is the probability that the real value lies
     * inside the ellipse or ellipsoid obtained by scaling its semi-axes by the standard deviation
     * factor, {@code F(factor^2; n)} for the chi-square distribution of {@code n} dimensions.
     * This is expressed as a value between 0 and 1, where 1 indicates a 100% confidence that
     * the real position is within provided accuracy.
     */
    protected double confidence;

    /**
     * Square root of singular values of decomposed covariance matrix.
     */
    protected double[] sqrtSingularValues;

    /**
     * Orthonormal matrix representing a rotation after decomposing covariance matrix.
     */
    protected Matrix u;

    /**
     * Covariance matrix representing the accuracy of an estimated position.
     */
    private Matrix covarianceMatrix;

    /**
     * Minimum square root of singular value of decomposed covariance matrix. Can be used to
     * determine the smallest accuracy on a geometric figure (i.e. the shortest semi-axis on
     * an ellipse or an ellipsoid).
     */
    private double minSqrtSingularValue = Double.POSITIVE_INFINITY;

    /**
     * Maximum square root of singular value of decomposed covariance matrix. Can be used to
     * determine the largest accuracy on a geometric figure (i.e. the largest semi-axis on
     * an ellipse or an ellipsoid).
     */
    private double maxSqrtSingularValue = Double.POSITIVE_INFINITY;

    /**
     * Average square root of singular value of decomposed covariance matrix. Can be used to
     * determine the average accuracy on a geometric figure (i.e. the average semi-axis on
     * an ellipse or an ellipsoid).
     */
    private double avgSqrtSingularValue = Double.POSITIVE_INFINITY;

    /**
     * Constructor.
     */
    protected Accuracy() {
        confidence = confidenceFromFactor(DEFAULT_STANDARD_DEVIATION_FACTOR);
    }

    /**
     * Constructor.
     *
     * @param covarianceMatrix covariance matrix to be set. Must be NxN where N
     *                         is the number of dimensions and positive definite.
     * @throws IllegalArgumentException                    if provided matrix is not square (it must also be
     *                                                     positive definite to be properly converted to a geometric figure - e.g. an ellipse or
     *                                                     an ellipsoid).
     * @throws NonSymmetricPositiveDefiniteMatrixException if provided matrix is not symmetric and
     *                                                     positive definite.
     */
    protected Accuracy(final Matrix covarianceMatrix) throws NonSymmetricPositiveDefiniteMatrixException {
        confidence = confidenceFromFactor(DEFAULT_STANDARD_DEVIATION_FACTOR);
        setCovarianceMatrix(covarianceMatrix);
    }

    /**
     * Constructor.
     *
     * @param confidence confidence of provided accuracy of an estimated position.
     * @throws IllegalArgumentException if provided value is not greater than 0 and up to 1, or is NaN.
     */
    protected Accuracy(final double confidence) {
        setConfidence(confidence);
    }

    /**
     * Constructor.
     *
     * @param covarianceMatrix covariance matrix to be set. Must be NxN where N
     *                         is the number of dimensions and positive definite.
     * @param confidence       confidence of provided accuracy of an estimated position.
     * @throws IllegalArgumentException                    if provided matrix is not square (it must also be
     *                                                     positive definite to be properly converted to a geometric figure - e.g. an ellipse or
     *                                                     an ellipsoid), or if provided confidence value is not greater than 0 and up to 1, or is NaN.
     * @throws NonSymmetricPositiveDefiniteMatrixException if provided matrix is not symmetric and
     *                                                     positive definite.
     */
    protected Accuracy(final Matrix covarianceMatrix, final double confidence)
            throws NonSymmetricPositiveDefiniteMatrixException {
        setCovarianceMatrix(covarianceMatrix);
        setConfidence(confidence);
    }

    /**
     * Gets covariance matrix representing the accuracy of an estimated point or measure.
     *
     * @return covariance matrix representing the accuracy of an estimated point or measure.
     */
    public Matrix getCovarianceMatrix() {
        return covarianceMatrix;
    }

    /**
     * Sets covariance matrix representing the accuracy of an estimated point or measure.
     *
     * @param covarianceMatrix covariance matrix representing the accuracy of an estimated
     *                         point or measure.
     * @throws IllegalArgumentException                    if provided matrix is not square (it must also be
     *                                                     positive definite to be properly converted to a geometric figure - e.g. an ellipse
     *                                                     or an ellipsoid).
     * @throws NonSymmetricPositiveDefiniteMatrixException if provided matrix is not symmetric and
     *                                                     positive definite.
     */
    public void setCovarianceMatrix(final Matrix covarianceMatrix) throws NonSymmetricPositiveDefiniteMatrixException {
        final var dims = getNumberOfDimensions();
        if (covarianceMatrix.getRows() != dims || covarianceMatrix.getColumns() != dims) {
            throw new IllegalArgumentException();
        }

        try {
            final var svdDecomposer = new SingularValueDecomposer();
            svdDecomposer.setInputMatrix(covarianceMatrix);
            svdDecomposer.decompose();

            final var singularValues = svdDecomposer.getSingularValues();
            final var sqrtSingularValues = new double[dims];

            var minSqrtSingularValue = Double.MAX_VALUE;
            var maxSqrtSingularValue = -Double.MAX_VALUE;
            var avgSqrtSingularValue = 0.0;
            var i = 0;
            for (final var singularValue : singularValues) {
                if (singularValue < 0.0) {
                    // matrix is not positive definite
                    throw new NonSymmetricPositiveDefiniteMatrixException();
                }

                final var sqrtSingularValue = Math.sqrt(singularValue);
                if (sqrtSingularValue < minSqrtSingularValue) {
                    minSqrtSingularValue = sqrtSingularValue;
                }
                if (sqrtSingularValue > maxSqrtSingularValue) {
                    maxSqrtSingularValue = sqrtSingularValue;
                }
                avgSqrtSingularValue += sqrtSingularValue / dims;

                sqrtSingularValues[i] = sqrtSingularValue;
                i++;
            }

            this.sqrtSingularValues = sqrtSingularValues;
            u = svdDecomposer.getU();

            this.minSqrtSingularValue = minSqrtSingularValue;
            this.maxSqrtSingularValue = maxSqrtSingularValue;
            this.avgSqrtSingularValue = avgSqrtSingularValue;

            this.covarianceMatrix = covarianceMatrix;
        } catch (final AlgebraException e) {
            throw new NonSymmetricPositiveDefiniteMatrixException(e);
        }
    }

    /**
     * Gets standard deviation factor to account for a given accuracy confidence.
     * Accuracy can be drawn as a geometric figure (ellipse in 2D, ellipsoid in 3D) whose semi-axes are
     * scaled by this factor. Assuming a Gaussian distribution the confidence is
     * {@code F(factor^2; n)}, where {@code F} is the chi-square cumulative distribution and {@code n}
     * the number of dimensions. For instance, a factor of 2.0 is 86.47% in 2D and 73.85% in 3D, and a
     * 95% confidence requires a factor of approximately 2.448 in 2D and 2.795 in 3D.
     *
     * @return standard deviation factor.
     */
    public double getStandardDeviationFactor() {
        return standardDeviationFactor;
    }

    /**
     * Sets standard deviation factor to account for a given accuracy confidence.
     * The confidence is updated to {@code F(factor^2; n)}, where {@code F} is the chi-square
     * cumulative distribution and {@code n} the number of dimensions. For instance, a factor of 2.0
     * is 86.47% in 2D and 73.85% in 3D, and a 95% confidence requires a factor of approximately
     * 2.448 in 2D and 2.795 in 3D.
     *
     * @param standardDeviationFactor standard deviation factor to be set.
     * @throws IllegalArgumentException if provided value is zero, negative or NaN, or if the confidence
     *                                  cannot be computed due to numerically unstable input.
     */
    public void setStandardDeviationFactor(final double standardDeviationFactor) {
        if (Double.isNaN(standardDeviationFactor) || standardDeviationFactor <= 0.0) {
            throw new IllegalArgumentException();
        }
        this.standardDeviationFactor = standardDeviationFactor;
        confidence = confidenceFromFactor(this.standardDeviationFactor);
    }

    /**
     * Gets confidence of provided accuracy of estimated point or measure.
     * This is the probability that the real point or measure lies inside the ellipse (2D) or
     * ellipsoid (3D) obtained by scaling the semi-axes by the standard deviation factor.
     * This is expressed as a value between 0 and 1, where 1 indicates a 100% confidence
     * that the real point or measure is within provided accuracy.
     *
     * @return confidence of provided accuracy of estimated point or measure.
     */
    public double getConfidence() {
        return confidence;
    }

    /**
     * Sets confidence of provided accuracy of estimated point or measure.
     * This is expressed as a value greater than 0 and up to 1, where 1 indicates a 100% confidence
     * that the real point or measure is within provided accuracy.
     * The standard deviation factor is updated to {@code sqrt(F^-1(confidence; n))}, where {@code F^-1}
     * is the inverse chi-square cumulative distribution and {@code n} the number of dimensions.
     * A confidence of 1.0 results in a factor of {@link Double#POSITIVE_INFINITY}. A confidence of 0.0 is
     * rejected, because it would result in a factor of 0.0 (a degenerate figure), which
     * {@link #setStandardDeviationFactor(double)} also rejects.
     *
     * @param confidence confidence of provided accuracy of estimated point or measure.
     * @throws IllegalArgumentException if provided value is zero, negative, greater than 1 or NaN, or if the
     *                                  factor cannot be computed due to numerically unstable input.
     */
    public void setConfidence(final double confidence) {
        if (Double.isNaN(confidence) || confidence <= 0.0 || confidence > 1.0) {
            throw new IllegalArgumentException();
        }
        this.confidence = confidence;
        standardDeviationFactor = factorFromConfidence(confidence);
    }

    /**
     * Gets smallest (best) accuracy in any direction (i.e. either 2D or 3D).
     * This value is represented by the smallest semi axis representing the ellipse or ellipsoid of accuracy.
     *
     * @return smallest accuracy in any direction.
     */
    public double getSmallestAccuracy() {
        return minSqrtSingularValue * standardDeviationFactor;
    }

    /**
     * Gets largest (worse) accuracy in any direction (i.e. either 2D or 3D).
     * This value is represented by the largest semi axis representing the ellipse or ellipsoid of accuracy.
     *
     * @return largest accuracy in any direction.
     */
    public double getLargestAccuracy() {
        return maxSqrtSingularValue * standardDeviationFactor;
    }

    /**
     * Gets average accuracy among all directions.
     * This value is equal to the average value of all semi axes representing the ellipse or ellipsoid of
     * accuracy.
     *
     * @return average accuracy among all directions.
     */
    public double getAverageAccuracy() {
        return avgSqrtSingularValue * standardDeviationFactor;
    }

    /**
     * Gets number of dimensions.
     * This is equal to 2 for 2D, and to 3 for 3D.
     * Implementations must return a constant that does not depend on any instance state, because this
     * method is called from the constructors of this class (to compute the default confidence and to
     * validate the covariance matrix), before the fields of any subclass are initialized.
     *
     * @return number of dimensions.
     */
    public abstract int getNumberOfDimensions();

    /**
     * Restores an instance from a serialization stream.
     * Instances serialized by versions prior to the chi-square conversion store the confidence of the
     * one-dimensional normal distribution, which does not match their standard deviation factor anymore.
     * Because the factor is what determines the size of the ellipse or ellipsoid, the factor is kept and,
     * if the stored confidence does not match it, the confidence is recomputed from it.
     *
     * @param in stream to read the instance from.
     * @throws IOException            if the stream cannot be read, or if the confidence cannot be recomputed.
     * @throws ClassNotFoundException if a class of a serialized object cannot be found.
     */
    @Serial
    private void readObject(final ObjectInputStream in) throws IOException, ClassNotFoundException {
        in.defaultReadObject();
        try {
            final var expectedConfidence = confidenceFromFactor(standardDeviationFactor);
            if (Double.isNaN(confidence)
                    || Math.abs(expectedConfidence - confidence) > CONFIDENCE_CONSISTENCY_TOLERANCE) {
                confidence = expectedConfidence;
            }
        } catch (final IllegalArgumentException e) {
            final var ex = new InvalidObjectException("Confidence cannot be computed from standard deviation factor");
            ex.initCause(e);
            throw ex;
        }
    }

    /**
     * Converts a standard deviation factor into a confidence using the chi-square distribution
     * with as many degrees of freedom as dimensions.
     *
     * @param factor standard deviation factor.
     * @return confidence.
     * @throws IllegalArgumentException if the distribution cannot be computed due to numerical instability.
     */
    private double confidenceFromFactor(final double factor) {
        if (Double.isInfinite(factor)) {
            return 1.0;
        }
        try {
            return ChiSqDist.cdf(factor * factor, getNumberOfDimensions());
        } catch (final MaxIterationsExceededException e) {
            throw new IllegalArgumentException(e);
        }
    }

    /**
     * Converts a confidence into a standard deviation factor using the inverse chi-square distribution
     * with as many degrees of freedom as dimensions.
     * A confidence of 1.0 is handled explicitly and results in positive infinity.
     *
     * @param confidence confidence, greater than 0 and up to 1.
     * @return standard deviation factor.
     * @throws IllegalArgumentException if the distribution cannot be computed due to numerical instability.
     */
    private double factorFromConfidence(final double confidence) {
        if (confidence >= 1.0) {
            return Double.POSITIVE_INFINITY;
        }
        try {
            return Math.sqrt(ChiSqDist.invcdf(confidence, getNumberOfDimensions()));
        } catch (final MaxIterationsExceededException e) {
            throw new IllegalArgumentException(e);
        }
    }
}
