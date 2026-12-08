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
package com.irurueta.geometry.estimators;

import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.EuclideanTransformation2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link LineCorrespondenceEuclideanTransformation2DRobustEstimator}:
 * {@code create(...)} factory methods, algebraic residual and refinement
 * fallback.
 * The test class implements the estimator listener so that it can be provided
 * to factory methods (as other tests of this project do, since no mocking
 * library is available); listener methods are never expected to be called.
 */
class LineCorrespondenceEuclideanTransformation2DRobustEstimatorTest
        implements LineCorrespondenceEuclideanTransformation2DRobustEstimatorListener {

    /**
     * Absolute error allowed when comparing residuals, which are computed at
     * round-off level from unit-norm parameters.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Factor applied to line parameters to check that residuals do not depend
     * on the homogeneous scale of lines.
     */
    private static final double LINE_FACTOR = -3.0;

    /**
     * Rotation angle, in radians, of the transformation used to check
     * refinement fallback.
     */
    private static final double THETA = 0.3;

    /**
     * Translation of the transformation used to check refinement fallback.
     */
    private static final double[] TRANSLATION = new double[]{1.0, -2.0};

    /**
     * Called when estimation starts. Not expected to be called.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateStart(final LineCorrespondenceEuclideanTransformation2DRobustEstimator estimator) {
        fail("No estimation is expected");
    }

    /**
     * Called when estimation ends. Not expected to be called.
     *
     * @param estimator estimator raising the event.
     */
    @Override
    public void onEstimateEnd(final LineCorrespondenceEuclideanTransformation2DRobustEstimator estimator) {
        fail("No estimation is expected");
    }

    /**
     * Called when estimation iterates. Not expected to be called.
     *
     * @param estimator estimator raising the event.
     * @param iteration current iteration.
     */
    @Override
    public void onEstimateNextIteration(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimator estimator, final int iteration) {
        fail("No estimation is expected");
    }

    /**
     * Called when estimation progress changes. Not expected to be called.
     *
     * @param estimator estimator raising the event.
     * @param progress  estimation progress.
     */
    @Override
    public void onEstimateProgressChange(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimator estimator, final float progress) {
        fail("No estimation is expected");
    }

    /**
     * Checks that minimum size and default robust method have their expected
     * values.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(LineCorrespondenceEuclideanTransformation2DEstimator.MINIMUM_SIZE,
                LineCorrespondenceEuclideanTransformation2DRobustEstimator.MINIMUM_SIZE);
        assertEquals(RobustEstimatorMethod.PROMEDS,
                LineCorrespondenceEuclideanTransformation2DRobustEstimator.DEFAULT_ROBUST_METHOD);
    }

    /**
     * Checks that factory method with a robust method creates an estimator of
     * the expected type without lines nor listener.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(method);

        assertEstimator(estimator, method, false, false, false);
    }

    /**
     * Checks that factory method with lines and a robust method creates an
     * estimator of the expected type having provided lines.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenLinesAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var inputLines = createLines();
        final var outputLines = createLines();

        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(inputLines,
                outputLines, method);

        assertEstimator(estimator, method, false, true, false);
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
    }

    /**
     * Checks that factory method with listener and a robust method creates an
     * estimator of the expected type having provided listener.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenListenerAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, method);

        assertEstimator(estimator, method, true, false, false);
    }

    /**
     * Checks that factory method with listener, lines and a robust method
     * creates an estimator of the expected type having provided listener and
     * lines.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenListenerLinesAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var inputLines = createLines();
        final var outputLines = createLines();

        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, inputLines,
                outputLines, method);

        assertEstimator(estimator, method, true, true, false);
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
    }

    /**
     * Checks that factory method with quality scores and a robust method
     * creates an estimator of the expected type, keeping quality scores only
     * for methods using them.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenQualityScoresAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var qualityScores = createQualityScores();

        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(qualityScores,
                method);

        assertEstimator(estimator, method, false, false, true);
        assertQualityScores(estimator, method, qualityScores);
    }

    /**
     * Checks that factory method with lines, quality scores and a robust
     * method creates an estimator of the expected type having provided data.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenLinesQualityScoresAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var inputLines = createLines();
        final var outputLines = createLines();
        final var qualityScores = createQualityScores();

        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(inputLines,
                outputLines, qualityScores, method);

        assertEstimator(estimator, method, false, true, true);
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertQualityScores(estimator, method, qualityScores);
    }

    /**
     * Checks that factory method with listener, quality scores and a robust
     * method creates an estimator of the expected type having provided data.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenListenerQualityScoresAndMethod_returnsExpectedEstimator(final RobustEstimatorMethod method) {
        final var qualityScores = createQualityScores();

        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, qualityScores,
                method);

        assertEstimator(estimator, method, true, false, true);
        assertQualityScores(estimator, method, qualityScores);
    }

    /**
     * Checks that factory method with listener, lines, quality scores and a
     * robust method creates an estimator of the expected type having provided
     * data.
     *
     * @param method robust estimator method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenListenerLinesQualityScoresAndMethod_returnsExpectedEstimator(
            final RobustEstimatorMethod method) {
        final var inputLines = createLines();
        final var outputLines = createLines();
        final var qualityScores = createQualityScores();

        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, inputLines,
                outputLines, qualityScores, method);

        assertEstimator(estimator, method, true, true, true);
        assertSame(inputLines, estimator.getInputLines());
        assertSame(outputLines, estimator.getOutputLines());
        assertQualityScores(estimator, method, qualityScores);
    }

    /**
     * Checks that factory methods without robust method create an estimator
     * using the default method (PROMedS) and having provided data.
     */
    @Test
    void create_whenNoMethod_returnsDefaultMethodEstimator() {
        final var inputLines = createLines();
        final var outputLines = createLines();
        final var qualityScores = createQualityScores();
        final var defaultMethod = LineCorrespondenceEuclideanTransformation2DRobustEstimator.DEFAULT_ROBUST_METHOD;

        assertEstimator(LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(), defaultMethod,
                false, false, false);
        assertEstimator(LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(inputLines, outputLines),
                defaultMethod, false, true, false);
        assertEstimator(LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this), defaultMethod,
                true, false, false);
        assertEstimator(LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, inputLines,
                outputLines), defaultMethod, true, true, false);
        assertEstimator(LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(qualityScores),
                defaultMethod, false, false, true);
        assertEstimator(LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(inputLines, outputLines,
                qualityScores), defaultMethod, false, true, true);
        assertEstimator(LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, qualityScores),
                defaultMethod, true, false, true);
        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, inputLines,
                outputLines, qualityScores);
        assertEstimator(estimator, defaultMethod, true, true, true);
        assertSame(qualityScores, estimator.getQualityScores());
    }

    /**
     * Checks that factory methods with invalid lines throw an
     * IllegalArgumentException.
     */
    @Test
    void create_whenInvalidLines_throwsIllegalArgumentException() {
        final var lines = createLines();
        final var emptyLines = new ArrayList<Line2D>();
        final var qualityScores = createQualityScores();

        assertThrows(IllegalArgumentException.class,
                () -> LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(emptyLines, emptyLines));
        assertThrows(IllegalArgumentException.class,
                () -> LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(lines, emptyLines));
        assertThrows(IllegalArgumentException.class,
                () -> LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, lines, emptyLines));
        assertThrows(IllegalArgumentException.class,
                () -> LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(lines, emptyLines,
                        qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(this, lines, emptyLines,
                        qualityScores));
    }

    /**
     * Checks that the residual of equal lines is zero regardless of their
     * homogeneous scale and sign, and that provided lines are not modified.
     */
    @Test
    void getResidual_whenEqualLinesWithDifferentScale_returnsZeroAndDoesNotModifyLines() {
        final var line = new Line2D(1.0, 2.0, 3.0);
        final var scaledLine = new Line2D(LINE_FACTOR, 2.0 * LINE_FACTOR, 3.0 * LINE_FACTOR);

        final var residual = LineCorrespondenceEuclideanTransformation2DRobustEstimator.getResidual(line,
                scaledLine);

        assertEquals(0.0, residual, ABSOLUTE_ERROR);
        assertEquals(1.0, line.getA(), 0.0);
        assertEquals(2.0, line.getB(), 0.0);
        assertEquals(3.0, line.getC(), 0.0);
        assertEquals(LINE_FACTOR, scaledLine.getA(), 0.0);
        assertEquals(2.0 * LINE_FACTOR, scaledLine.getB(), 0.0);
        assertEquals(3.0 * LINE_FACTOR, scaledLine.getC(), 0.0);
        assertFalse(line.isNormalized());
        assertFalse(scaledLine.isNormalized());
    }

    /**
     * Checks that the residual of lines having orthogonal parameter vectors is
     * one.
     */
    @Test
    void getResidual_whenOrthogonalParameters_returnsOne() {
        final var line1 = new Line2D(1.0, 0.0, 0.0);
        final var line2 = new Line2D(0.0, 1.0, 0.0);

        final var residual = LineCorrespondenceEuclideanTransformation2DRobustEstimator.getResidual(line1, line2);

        assertEquals(1.0, residual, ABSOLUTE_ERROR);
    }

    /**
     * Checks that refinement is not attempted when it is disabled, so that
     * provided transformation is returned.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void attemptRefine_whenRefinementDisabled_returnsProvidedTransformation() throws LockedException {
        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(createLines(),
                createLines(), RobustEstimatorMethod.RANSAC);
        estimator.setResultRefined(false);
        final var transformation = createTransformation();

        final var result = estimator.attemptRefine(transformation);

        assertSame(transformation, result);
        assertNull(estimator.getCovariance());
    }

    /**
     * Checks that when refinement fails (no inliers data is available because
     * no estimation was made), provided transformation is returned and no
     * exception escapes.
     *
     * @throws LockedException if estimator is locked.
     */
    @Test
    void attemptRefine_whenRefinementFails_returnsProvidedTransformation() throws LockedException {
        final var estimator = LineCorrespondenceEuclideanTransformation2DRobustEstimator.create(createLines(),
                createLines(), RobustEstimatorMethod.RANSAC);
        estimator.setResultRefined(true);
        estimator.setCovarianceKept(true);
        final var transformation = createTransformation();

        final var result = estimator.attemptRefine(transformation);

        assertSame(transformation, result);
        assertNull(estimator.getCovariance());
    }

    /**
     * Asserts that provided estimator has expected type and state.
     *
     * @param estimator   estimator to be checked.
     * @param method      expected robust method.
     * @param hasListener true if estimator is expected to have this listener.
     * @param hasLines    true if estimator is expected to have lines.
     * @param hasScores   true if quality scores were provided to the factory.
     */
    private void assertEstimator(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimator estimator,
            final RobustEstimatorMethod method, final boolean hasListener, final boolean hasLines,
            final boolean hasScores) {
        final var expectedClass = switch (method) {
            case LMEDS -> LMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator.class;
            case MSAC -> MSACLineCorrespondenceEuclideanTransformation2DRobustEstimator.class;
            case PROSAC -> PROSACLineCorrespondenceEuclideanTransformation2DRobustEstimator.class;
            case PROMEDS -> PROMedSLineCorrespondenceEuclideanTransformation2DRobustEstimator.class;
            default -> RANSACLineCorrespondenceEuclideanTransformation2DRobustEstimator.class;
        };
        final var expectedMethod = method == RobustEstimatorMethod.LMEDS || method == RobustEstimatorMethod.MSAC
                || method == RobustEstimatorMethod.PROSAC || method == RobustEstimatorMethod.PROMEDS
                ? method : RobustEstimatorMethod.RANSAC;

        assertInstanceOf(expectedClass, estimator);
        assertEquals(expectedMethod, estimator.getMethod());
        if (hasListener) {
            assertSame(this, estimator.getListener());
        } else {
            assertNull(estimator.getListener());
        }
        if (!hasLines) {
            assertNull(estimator.getInputLines());
            assertNull(estimator.getOutputLines());
        }
        final var usesScores = expectedMethod == RobustEstimatorMethod.PROSAC
                || expectedMethod == RobustEstimatorMethod.PROMEDS;
        assertEquals(hasLines && (!usesScores || hasScores), estimator.isReady());
        assertEquals(LineCorrespondenceEuclideanTransformation2DRobustEstimator.MINIMUM_SIZE,
                estimator.getMinimumLines());
    }

    /**
     * Asserts that provided estimator keeps quality scores only if its method
     * uses them.
     *
     * @param estimator     estimator to be checked.
     * @param method        robust method provided to the factory.
     * @param qualityScores quality scores provided to the factory.
     */
    private static void assertQualityScores(
            final LineCorrespondenceEuclideanTransformation2DRobustEstimator estimator,
            final RobustEstimatorMethod method, final double[] qualityScores) {
        if (method == RobustEstimatorMethod.PROSAC || method == RobustEstimatorMethod.PROMEDS) {
            assertSame(qualityScores, estimator.getQualityScores());
        } else {
            assertNull(estimator.getQualityScores());
        }
    }

    /**
     * Creates a list containing the minimum number of (empty) lines.
     *
     * @return list of lines.
     */
    private static List<Line2D> createLines() {
        final var lines = new ArrayList<Line2D>();
        for (var i = 0; i < LineCorrespondenceEuclideanTransformation2DRobustEstimator.MINIMUM_SIZE; i++) {
            lines.add(new Line2D());
        }
        return lines;
    }

    /**
     * Creates quality scores for the minimum number of lines.
     *
     * @return quality scores.
     */
    private static double[] createQualityScores() {
        return new double[LineCorrespondenceEuclideanTransformation2DRobustEstimator.MINIMUM_SIZE];
    }

    /**
     * Creates a Euclidean transformation.
     *
     * @return a Euclidean transformation.
     */
    private static EuclideanTransformation2D createTransformation() {
        return new EuclideanTransformation2D(new Rotation2D(THETA), TRANSLATION);
    }
}
