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
package com.irurueta.geometry.refiners;

import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.MetricTransformation2D;
import com.irurueta.geometry.Rotation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link LineCorrespondenceMetricTransformation2DRefiner}.
 * Test data is generated with a fixed seed and by transforming random lines
 * directly with a known metric transformation, so tests are deterministic.
 * The test class itself acts as the refiner listener (the project has no
 * mocking library), following the other refiner tests.
 */
class LineCorrespondenceMetricTransformation2DRefinerTest implements RefinerListener<MetricTransformation2D> {

    /**
     * Seed used to generate deterministic random data.
     */
    private static final long SEED = 74L;

    /**
     * Minimum value of random line coefficients and translation coordinates.
     */
    private static final double MIN_RANDOM_VALUE = -1.0;

    /**
     * Maximum value of random line coefficients and translation coordinates.
     */
    private static final double MAX_RANDOM_VALUE = 1.0;

    /**
     * Minimum random rotation angle expressed in degrees.
     */
    private static final double MIN_RANDOM_DEGREES = -180.0;

    /**
     * Maximum random rotation angle expressed in degrees.
     */
    private static final double MAX_RANDOM_DEGREES = 180.0;

    /**
     * Minimum random scale.
     */
    private static final double MIN_SCALE = 0.5;

    /**
     * Maximum random scale.
     */
    private static final double MAX_SCALE = 2.0;

    /**
     * Number of line correspondences.
     */
    private static final int NUM_LINES = 30;

    /**
     * Relative perturbation applied to the scale of the initial estimation.
     */
    private static final double SCALE_PERTURBATION = 1.05;

    /**
     * Perturbation applied to the rotation angle (radians) of the initial
     * estimation.
     */
    private static final double THETA_PERTURBATION = 0.05;

    /**
     * Perturbation applied to each translation coordinate of the initial
     * estimation.
     */
    private static final double TRANSLATION_PERTURBATION = 0.05;

    /**
     * Refinement standard deviation used in tests.
     */
    private static final double REFINEMENT_STANDARD_DEVIATION = 1e-6;

    /**
     * Arbitrary refinement standard deviation used to check setters.
     */
    private static final double OTHER_REFINEMENT_STANDARD_DEVIATION = 0.5;

    /**
     * Number of refined parameters (scale, angle and 2D translation), which is
     * the size of the covariance matrix.
     */
    private static final int NUM_PARAMS = 4;

    /**
     * Index of a sample replaced by a null line to force a failure.
     */
    private static final int FAILING_SAMPLE_INDEX = 3;

    /**
     * Absolute error to compare results obtained by both refine overloads on
     * the same data (same deterministic computation).
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Number of times refinement start has been notified.
     */
    private int refineStart;

    /**
     * Number of times refinement end has been notified.
     */
    private int refineEnd;

    /**
     * Last value of error decreased notified on refinement end.
     */
    private boolean lastErrorDecreased;

    /**
     * Called when refinement starts. Checks that refiner is locked.
     *
     * @param refiner           refiner raising the event.
     * @param initialEstimation initial estimation.
     */
    @Override
    public void onRefineStart(final Refiner<MetricTransformation2D> refiner,
                              final MetricTransformation2D initialEstimation) {
        refineStart++;
        checkLocked((LineCorrespondenceMetricTransformation2DRefiner) refiner);
    }

    /**
     * Called when refinement ends. Checks that refiner is locked.
     *
     * @param refiner           refiner raising the event.
     * @param initialEstimation initial estimation.
     * @param result            refined result.
     * @param errorDecreased    true if error decreased.
     */
    @Override
    public void onRefineEnd(final Refiner<MetricTransformation2D> refiner,
                            final MetricTransformation2D initialEstimation,
                            final MetricTransformation2D result,
                            final boolean errorDecreased) {
        refineEnd++;
        lastErrorDecreased = errorDecreased;
        checkLocked((LineCorrespondenceMetricTransformation2DRefiner) refiner);
    }

    /**
     * Checks value of public constants.
     */
    @Test
    void constants_whenAccessed_haveExpectedValues() {
        assertEquals(1e-6, LineCorrespondenceMetricTransformation2DRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION,
                0.0);
    }

    /**
     * Checks that every constructor sets expected values.
     */
    @Test
    void constructor_whenEachOverloadIsUsed_setsExpectedValues() {
        final var data = createData();
        final var inliersData = data.inliersData();

        var refiner = new LineCorrespondenceMetricTransformation2DRefiner();

        assertEquals(LineCorrespondenceMetricTransformation2DRefiner.DEFAULT_REFINEMENT_STANDARD_DEVIATION,
                refiner.getRefinementStandardDeviation(), 0.0);
        assertNull(refiner.getSamples1());
        assertNull(refiner.getSamples2());
        assertFalse(refiner.isReady());
        assertNull(refiner.getInliers());
        assertNull(refiner.getResiduals());
        assertEquals(0, refiner.getNumInliers());
        assertEquals(0, refiner.getTotalSamples());
        assertNull(refiner.getInitialEstimation());
        assertFalse(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());

        refiner = new LineCorrespondenceMetricTransformation2DRefiner(data.initialEstimation(), true,
                inliersData.getInliers(), inliersData.getResiduals(), inliersData.getNumInliers(),
                data.inputLines(), data.outputLines(), REFINEMENT_STANDARD_DEVIATION);

        assertConstructedValues(refiner, data);

        refiner = new LineCorrespondenceMetricTransformation2DRefiner(data.initialEstimation(), true, inliersData,
                data.inputLines(), data.outputLines(), REFINEMENT_STANDARD_DEVIATION);

        assertConstructedValues(refiner, data);
    }

    /**
     * Checks that refinement standard deviation can be set when not locked.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setRefinementStandardDeviation_whenNotLocked_getRefinementStandardDeviationReturnsSameValue()
            throws LockedException {
        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner();

        refiner.setRefinementStandardDeviation(OTHER_REFINEMENT_STANDARD_DEVIATION);

        assertEquals(OTHER_REFINEMENT_STANDARD_DEVIATION, refiner.getRefinementStandardDeviation(), 0.0);
    }

    /**
     * Checks that listener can be set.
     */
    @Test
    void setListener_whenValid_getListenerReturnsSameValue() {
        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner();

        refiner.setListener(this);

        assertSame(this, refiner.getListener());
    }

    /**
     * Checks that samples, inliers data and initial estimation can be set,
     * making the refiner ready.
     *
     * @throws LockedException never thrown.
     */
    @Test
    void setSamplesInliersDataAndInitialEstimation_whenAllSet_isReadyReturnsTrue() throws LockedException {
        final var data = createData();
        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner();

        refiner.setSamples1(data.inputLines());
        refiner.setSamples2(data.outputLines());
        refiner.setInliersData(data.inliersData());
        assertFalse(refiner.isReady());

        refiner.setInitialEstimation(data.initialEstimation());
        refiner.setCovarianceKept(true);

        assertSame(data.inputLines(), refiner.getSamples1());
        assertSame(data.outputLines(), refiner.getSamples2());
        assertSame(data.initialEstimation(), refiner.getInitialEstimation());
        assertTrue(refiner.isCovarianceKept());
        assertTrue(refiner.isReady());
    }

    /**
     * Checks that refining a perturbed estimation lowers the total residual,
     * notifies the listener and does not modify provided lines.
     *
     * @throws Exception if refinement fails unexpectedly.
     */
    @Test
    void refine_whenPerturbedEstimation_decreasesTotalResidualAndKeepsInputLines() throws Exception {
        final var data = createData();
        final var inputCopies = copy(data.inputLines());
        final var outputCopies = copy(data.outputLines());

        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner(data.initialEstimation(), false,
                data.inliersData(), data.inputLines(), data.outputLines(), REFINEMENT_STANDARD_DEVIATION);
        refiner.setListener(this);
        reset();

        final var result = new MetricTransformation2D();
        final var improved = refiner.refine(result);

        assertTrue(improved);
        assertTrue(lastErrorDecreased);
        assertEquals(1, refineStart);
        assertEquals(1, refineEnd);
        assertFalse(refiner.isLocked());
        assertTrue(totalResidual(result, data) < totalResidual(data.initialEstimation(), data));
        assertNull(refiner.getCovariance());
        assertSameLines(inputCopies, data.inputLines());
        assertSameLines(outputCopies, data.outputLines());
    }

    /**
     * Checks that both refine overloads return the same result.
     *
     * @throws Exception if refinement fails unexpectedly.
     */
    @Test
    void refine_whenBothOverloadsAreUsed_returnSameResult() throws Exception {
        final var data = createData();
        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner(data.initialEstimation(), false,
                data.inliersData(), data.inputLines(), data.outputLines(), REFINEMENT_STANDARD_DEVIATION);
        refiner.setListener(this);
        reset();

        final var result1 = new MetricTransformation2D();
        refiner.refine(result1);
        final var result2 = refiner.refine();

        assertEquals(2, refineStart);
        assertEquals(2, refineEnd);
        assertTrue(result1.asMatrix().equals(result2.asMatrix(), ABSOLUTE_ERROR));
    }

    /**
     * Checks that covariance is kept after refinement when requested.
     *
     * @throws Exception if refinement fails unexpectedly.
     */
    @Test
    void refine_whenCovarianceKept_setsCovariance() throws Exception {
        final var data = createData();
        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner(data.initialEstimation(), true,
                data.inliersData(), data.inputLines(), data.outputLines(), REFINEMENT_STANDARD_DEVIATION);

        assertNull(refiner.getCovariance());

        refiner.refine(new MetricTransformation2D());

        final var covariance = refiner.getCovariance();
        assertNotNull(covariance);
        assertEquals(NUM_PARAMS, covariance.getRows());
        assertEquals(NUM_PARAMS, covariance.getColumns());
    }

    /**
     * Checks that covariance is not kept after refinement when not requested.
     *
     * @throws Exception if refinement fails unexpectedly.
     */
    @Test
    void refine_whenCovarianceNotKept_covarianceIsNull() throws Exception {
        final var data = createData();
        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner(data.initialEstimation(), false,
                data.inliersData(), data.inputLines(), data.outputLines(), REFINEMENT_STANDARD_DEVIATION);

        refiner.refine(new MetricTransformation2D());

        assertNull(refiner.getCovariance());
    }

    /**
     * Checks that when refinement fails with an unchecked exception (a null
     * inlier line), result falls back to the initial estimation, no
     * improvement is reported and the refiner is unlocked.
     *
     * @throws Exception if refinement fails unexpectedly.
     */
    @Test
    void refine_whenRuntimeExceptionOccurs_returnsFalseAndResultIsInitialEstimation() throws Exception {
        final var data = createData();
        final var inputLines = new ArrayList<>(data.inputLines());
        inputLines.set(FAILING_SAMPLE_INDEX, null);

        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner(data.initialEstimation(), true,
                data.inliersData(), inputLines, data.outputLines(), REFINEMENT_STANDARD_DEVIATION);
        refiner.setListener(this);
        reset();

        final var result = new MetricTransformation2D();
        final var improved = refiner.refine(result);

        assertFalse(improved);
        assertFalse(lastErrorDecreased);
        assertEquals(1, refineStart);
        assertEquals(1, refineEnd);
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertTrue(data.initialEstimation().asMatrix().equals(result.asMatrix(), 0.0));
    }

    /**
     * Checks that refining without required data throws NotReadyException.
     */
    @Test
    void refine_whenNotReady_throwsNotReadyException() {
        final var refiner = new LineCorrespondenceMetricTransformation2DRefiner();

        assertThrows(NotReadyException.class, refiner::refine);
        assertThrows(NotReadyException.class, () -> refiner.refine(new MetricTransformation2D()));
        assertFalse(refiner.isLocked());
    }

    /**
     * Checks values set by the non-empty constructors.
     *
     * @param refiner refiner to check.
     * @param data    data used to build the refiner.
     */
    private static void assertConstructedValues(final LineCorrespondenceMetricTransformation2DRefiner refiner,
                                                final TestData data) {
        final var inliersData = data.inliersData();
        assertEquals(REFINEMENT_STANDARD_DEVIATION, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(data.inputLines(), refiner.getSamples1());
        assertSame(data.outputLines(), refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliersData.getInliers(), refiner.getInliers());
        assertSame(inliersData.getResiduals(), refiner.getResiduals());
        assertEquals(inliersData.getNumInliers(), refiner.getNumInliers());
        assertEquals(NUM_LINES, refiner.getTotalSamples());
        assertSame(data.initialEstimation(), refiner.getInitialEstimation());
        assertTrue(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());
    }

    /**
     * Creates deterministic test data: a random metric transformation, random
     * input lines, their exactly transformed output lines (all inliers) and a
     * perturbed initial estimation.
     *
     * @return test data.
     */
    private static TestData createData() {
        final var randomizer = new UniformRandomizer(new Random(SEED));

        final var theta = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var scale = randomizer.nextDouble(MIN_SCALE, MAX_SCALE);
        final var translation = new double[]{
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)};
        final var transformation = new MetricTransformation2D(new Rotation2D(theta), translation, scale);

        final var inputLines = new ArrayList<Line2D>();
        final var outputLines = new ArrayList<Line2D>();
        for (var i = 0; i < NUM_LINES; i++) {
            final var inputLine = new Line2D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var outputLine = new Line2D();
            transformation.transform(new Line2D(inputLine.getA(), inputLine.getB(), inputLine.getC()), outputLine);
            inputLines.add(inputLine);
            outputLines.add(outputLine);
        }

        final var inliers = new BitSet(NUM_LINES);
        inliers.set(0, NUM_LINES);
        final var residuals = new double[NUM_LINES];
        final var inliersData = new TestInliersData(inliers, residuals, NUM_LINES);

        final var initialTranslation = new double[]{
                translation[0] + TRANSLATION_PERTURBATION,
                translation[1] - TRANSLATION_PERTURBATION};
        final var initialEstimation = new MetricTransformation2D(new Rotation2D(theta + THETA_PERTURBATION),
                initialTranslation, scale * SCALE_PERTURBATION);

        return new TestData(initialEstimation, inputLines, outputLines, inliersData);
    }

    /**
     * Computes the total algebraic residual of a transformation on copies of
     * the provided lines.
     *
     * @param transformation transformation to evaluate.
     * @param data           test data.
     * @return total residual.
     */
    private static double totalResidual(final MetricTransformation2D transformation, final TestData data) {
        var result = 0.0;
        for (var i = 0; i < NUM_LINES; i++) {
            final var input = data.inputLines().get(i);
            final var output = data.outputLines().get(i);
            final var inputCopy = new Line2D(input.getA(), input.getB(), input.getC());
            final var outputCopy = new Line2D(output.getA(), output.getB(), output.getC());
            final var transformed = new Line2D();
            transformation.transform(inputCopy, transformed);
            result += 1.0 - Math.abs(outputCopy.dotProduct(transformed));
        }
        return result;
    }

    /**
     * Creates copies of provided lines.
     *
     * @param lines lines to be copied.
     * @return copies.
     */
    private static List<Line2D> copy(final List<Line2D> lines) {
        final var result = new ArrayList<Line2D>();
        for (final var line : lines) {
            result.add(new Line2D(line.getA(), line.getB(), line.getC()));
        }
        return result;
    }

    /**
     * Asserts that two lists of lines have exactly the same coefficients.
     *
     * @param expected expected lines.
     * @param actual   actual lines.
     */
    private static void assertSameLines(final List<Line2D> expected, final List<Line2D> actual) {
        assertEquals(expected.size(), actual.size());
        for (var i = 0; i < expected.size(); i++) {
            assertEquals(expected.get(i).getA(), actual.get(i).getA(), 0.0);
            assertEquals(expected.get(i).getB(), actual.get(i).getB(), 0.0);
            assertEquals(expected.get(i).getC(), actual.get(i).getC(), 0.0);
        }
    }

    /**
     * Resets listener counters.
     */
    private void reset() {
        refineStart = 0;
        refineEnd = 0;
        lastErrorDecreased = false;
    }

    /**
     * Checks that a refiner is locked and that all setters and refinement
     * methods throw LockedException.
     *
     * @param refiner refiner to check.
     */
    private static void checkLocked(final LineCorrespondenceMetricTransformation2DRefiner refiner) {
        assertTrue(refiner.isLocked());
        assertThrows(LockedException.class, () -> refiner.setInitialEstimation(null));
        assertThrows(LockedException.class, () -> refiner.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> refiner.refine(null));
        assertThrows(LockedException.class, refiner::refine);
        assertThrows(LockedException.class, () -> refiner.setInliers(null));
        assertThrows(LockedException.class, () -> refiner.setResiduals(null));
        assertThrows(LockedException.class, () -> refiner.setNumInliers(0));
        assertThrows(LockedException.class, () -> refiner.setInliersData(null));
        assertThrows(LockedException.class, () -> refiner.setSamples1(null));
        assertThrows(LockedException.class, () -> refiner.setSamples2(null));
        assertThrows(LockedException.class, () -> refiner.setRefinementStandardDeviation(0.0));
    }

    /**
     * Test data.
     *
     * @param initialEstimation perturbed initial estimation.
     * @param inputLines        input lines.
     * @param outputLines       output lines.
     * @param inliersData       inliers data (all samples are inliers).
     */
    private record TestData(MetricTransformation2D initialEstimation, List<Line2D> inputLines,
                            List<Line2D> outputLines, InliersData inliersData) {
    }

    /**
     * Inliers data built directly from known inliers. {@link InliersData} is an
     * abstract value holder of irurueta-numerical whose concrete subclasses
     * have no public constructor, hence this minimal subclass.
     */
    private static final class TestInliersData extends InliersData {

        /**
         * Inliers.
         */
        private final BitSet inliers;

        /**
         * Constructor.
         *
         * @param inliers    inliers.
         * @param residuals  residuals.
         * @param numInliers number of inliers.
         */
        private TestInliersData(final BitSet inliers, final double[] residuals, final int numInliers) {
            this.inliers = inliers;
            this.residuals = residuals;
            this.numInliers = numInliers;
        }

        /**
         * Returns inliers.
         *
         * @return inliers.
         */
        @Override
        public BitSet getInliers() {
            return inliers;
        }
    }
}
