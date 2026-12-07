/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.RANSACEuclideanTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class EuclideanTransformation2DRefinerTest implements RefinerListener<EuclideanTransformation2D> {

    private static final double MIN_RANDOM_VALUE = -1000.0;
    private static final double MAX_RANDOM_VALUE = 1000.0;

    private static final double MIN_RANDOM_DEGREES = -180.0;
    private static final double MAX_RANDOM_DEGREES = 180.0;

    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final double LARGE_ABSOLUTE_ERROR = 1e-4;

    private static final double PERTURBATION_RADIANS = 1e-3;

    private static final double PERTURBATION_TRANSLATION = 0.5;

    private static final int MIN_POINTS = 50;
    private static final int MAX_POINTS = 100;

    private static final int PERCENTAGE_OUTLIER = 20;

    private static final double STD_ERROR = 100.0;
    private static final double THRESHOLD = 1e-6;

    private static final int TIMES = 100;

    private static final long[] COLINEAR_SEEDS = {2L, 4L, 5L, 6L, 7L};

    private int refineStart;
    private int refineEnd;

    @Override
    public void onRefineStart(
            final Refiner<EuclideanTransformation2D> refiner, final EuclideanTransformation2D initialEstimation) {
        refineStart++;
        checkLocked((EuclideanTransformation2DRefiner) refiner);
    }

    @Override
    public void onRefineEnd(
            final Refiner<EuclideanTransformation2D> refiner, final EuclideanTransformation2D initialEstimation,
            final EuclideanTransformation2D result, boolean errorDecreased) {
        refineEnd++;
        checkLocked((EuclideanTransformation2DRefiner) refiner);
    }

    @Test
    void constructor_whenEachOverloadIsUsed_setsExpectedValues()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();
        final var transformation = estimator.estimate();
        final var inliersData = estimator.getInliersData();
        final var inliers = inliersData.getInliers();
        final var residuals = inliersData.getResiduals();
        final var numInliers = inliersData.getNumInliers();
        final var refinementStandardDeviation = estimator.getThreshold();
        final var samples1 = estimator.getInputPoints();
        final var samples2 = estimator.getOutputPoints();

        assertNotNull(transformation);
        assertNotNull(inliersData);

        // test empty constructor
        var refiner = new EuclideanTransformation2DRefiner();

        // check default values
        assertEquals(0.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertNull(refiner.getSamples1());
        assertNull(refiner.getSamples2());
        assertFalse(refiner.isReady());
        assertNull(refiner.getInliers());
        assertEquals(0, refiner.getNumInliers());
        assertEquals(0, refiner.getTotalSamples());
        assertNull(refiner.getInitialEstimation());
        assertFalse(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());

        // test non-empty constructor
        refiner = new EuclideanTransformation2DRefiner(transformation, true, inliers, residuals,
                numInliers, samples1, samples2, refinementStandardDeviation);

        // check default values
        assertEquals(refiner.getRefinementStandardDeviation(), refinementStandardDeviation, 0.0);
        assertSame(samples1, refiner.getSamples1());
        assertSame(samples2, refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(numInliers, refiner.getNumInliers());
        assertEquals(samples1.size(), refiner.getTotalSamples());
        assertSame(transformation, refiner.getInitialEstimation());
        assertTrue(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());

        refiner = new EuclideanTransformation2DRefiner(transformation, true, inliersData, samples1,
                samples2, refinementStandardDeviation);

        // check default values
        assertEquals(refiner.getRefinementStandardDeviation(), refinementStandardDeviation, 0.0);
        assertSame(samples1, refiner.getSamples1());
        assertSame(samples2, refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(numInliers, refiner.getNumInliers());
        assertEquals(samples1.size(), refiner.getTotalSamples());
        assertSame(transformation, refiner.getInitialEstimation());
        assertTrue(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());
    }

    @Test
    void setListener_whenValid_getListenerReturnsSameValue() {
        final var refiner = new EuclideanTransformation2DRefiner();

        // check default value
        assertNull(refiner.getListener());

        // set new value
        refiner.setListener(this);

        // check correctness
        assertSame(this, refiner.getListener());
    }

    @Test
    void setRefinementStandardDeviation_whenValid_getRefinementStandardDeviationReturnsSameValue()
            throws LockedException {
        final var refiner = new EuclideanTransformation2DRefiner();

        // check default value
        assertEquals(0.0, refiner.getRefinementStandardDeviation(), 0.0);

        // set new value
        final var randomizer = new UniformRandomizer();
        final var refinementStandardDeviation = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        refiner.setRefinementStandardDeviation(refinementStandardDeviation);

        // check correctness
        assertEquals(refinementStandardDeviation, refiner.getRefinementStandardDeviation(), 0.0);
    }

    @Test
    void setSamples1_whenValid_getSamples1ReturnsSameValue() throws LockedException {
        final var refiner = new EuclideanTransformation2DRefiner();

        // check default value
        assertNull(refiner.getSamples1());

        // set new value
        final var samples1 = new ArrayList<Point2D>();
        refiner.setSamples1(samples1);

        // check correctness
        assertSame(samples1, refiner.getSamples1());
    }

    @Test
    void setSamples2_whenValid_getSamples2ReturnsSameValue() throws LockedException {
        final var refiner = new EuclideanTransformation2DRefiner();

        // check default value
        assertNull(refiner.getSamples2());

        // set new value
        final var samples2 = new ArrayList<Point2D>();
        refiner.setSamples2(samples2);

        // check correctness
        assertSame(samples2, refiner.getSamples2());
    }

    @Test
    void setInliers_whenValid_getInliersReturnsSameValue()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();

        assertNotNull(estimator.estimate());
        final var inliersData = estimator.getInliersData();
        final var inliers = inliersData.getInliers();

        final var refiner = new EuclideanTransformation2DRefiner();

        // check default value
        assertNull(refiner.getInliers());

        // set new value
        refiner.setInliers(inliers);

        // check correctness
        assertSame(inliers, refiner.getInliers());
    }

    @Test
    void setResiduals_whenValid_getResidualsReturnsSameValue()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();

        assertNotNull(estimator.estimate());
        final var inliersData = estimator.getInliersData();
        final var residuals = inliersData.getResiduals();

        final var refiner = new EuclideanTransformation2DRefiner();

        // check default value
        assertNull(refiner.getResiduals());

        // set new value
        refiner.setResiduals(residuals);

        // check correctness
        assertSame(residuals, refiner.getResiduals());
    }

    @Test
    void setNumInliers_whenValidAndZero_getNumInliersReturnsSameValueAndZeroThrows()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();

        assertNotNull(estimator.estimate());
        final var inliersData = estimator.getInliersData();
        final var numInliers = inliersData.getNumInliers();

        final var refiner = new EuclideanTransformation2DRefiner();

        // check default value
        assertEquals(0, refiner.getNumInliers());

        // set new value
        refiner.setNumInliers(numInliers);

        // check correctness
        assertEquals(numInliers, refiner.getNumInliers());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> refiner.setNumInliers(0));
    }

    @Test
    void setInliersData_whenValid_getInliersResidualsAndNumInliersReturnSameValues()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();

        assertNotNull(estimator.estimate());
        final var inliersData = estimator.getInliersData();

        final var refiner = new EuclideanTransformation2DRefiner();

        // check default values
        assertNull(refiner.getInliers());
        assertNull(refiner.getResiduals());
        assertEquals(0, refiner.getNumInliers());

        // set new value
        refiner.setInliersData(inliersData);

        // check correctness
        assertSame(inliersData.getInliers(), refiner.getInliers());
        assertSame(inliersData.getResiduals(), refiner.getResiduals());
        assertEquals(inliersData.getNumInliers(), refiner.getNumInliers());
    }

    @Test
    void setInitialEstimation_whenValid_getInitialEstimationReturnsSameValue() throws LockedException {
        final var refiner = new EuclideanTransformation2DRefiner();

        // check default values
        assertNull(refiner.getInitialEstimation());

        // set new value
        final var transformation = new EuclideanTransformation2D();
        refiner.setInitialEstimation(transformation);

        // check correctness
        assertSame(transformation, refiner.getInitialEstimation());
    }

    @Test
    void setCovarianceKept_whenTrue_isCovarianceKeptReturnsTrue() throws LockedException {
        final var refiner = new EuclideanTransformation2DRefiner();

        // check default values
        assertFalse(refiner.isCovarianceKept());

        // set new value
        refiner.setCovarianceKept(true);

        // check correctness
        assertTrue(refiner.isCovarianceKept());
    }

    @Test
    void refine_whenValidInput_bothOverloadsReturnSameResult()
            throws LockedException, NotReadyException, RobustEstimatorException, RefinerException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var estimator = createRobustEstimator();

            final var transformation = estimator.estimate();
            final var inliersData = estimator.getInliersData();
            final var refineStandardDeviation = estimator.getThreshold();
            final var samples1 = estimator.getInputPoints();
            final var samples2 = estimator.getOutputPoints();

            final var refiner = new EuclideanTransformation2DRefiner(transformation, true, inliersData,
                    samples1, samples2, refineStandardDeviation);
            refiner.setListener(this);

            final var result1 = new EuclideanTransformation2D();

            reset();
            assertEquals(0, refineStart);
            assertEquals(0, refineEnd);

            try {
                if (!refiner.refine(result1)) {
                    continue;
                }
            } catch (Exception e) {
                continue;
            }

            final var result2 = refiner.refine();

            assertEquals(2, refineStart);
            assertEquals(2, refineEnd);

            assertTrue(result1.asMatrix().equals(result2.asMatrix(), ABSOLUTE_ERROR));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void refine_whenInitialEstimationIsPerturbed_convergesToExactTransformation()
            throws LockedException, NotReadyException, RefinerException {
        final var randomizer = new UniformRandomizer();
        for (var t = 0; t < TIMES; t++) {
            final var transformation = createTransformation();

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
            final var inputPoints = new ArrayList<Point2D>();
            final var outputPoints = new ArrayList<Point2D>();
            for (var i = 0; i < nPoints; i++) {
                final var inputPoint = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                inputPoints.add(inputPoint);
                outputPoints.add(transformation.transformAndReturnNew(inputPoint));
            }

            // initial estimation slightly off the exact transformation, as a robust
            // estimator may return when its best sample contains a nearly-inlier outlier
            final var translation = transformation.getTranslation();
            final var initialEstimation = new EuclideanTransformation2D(
                    new Rotation2D(transformation.getRotation().getTheta() + PERTURBATION_RADIANS),
                    new double[]{translation[0] + PERTURBATION_TRANSLATION,
                            translation[1] - PERTURBATION_TRANSLATION});

            final var inliers = new BitSet(nPoints);
            inliers.set(0, nPoints);
            final var residuals = new double[nPoints];
            for (var i = 0; i < nPoints; i++) {
                residuals[i] = outputPoints.get(i).distanceTo(initialEstimation.transformAndReturnNew(
                        inputPoints.get(i)));
            }

            final var refiner = new EuclideanTransformation2DRefiner(initialEstimation, false, inliers,
                    residuals, nPoints, inputPoints, outputPoints, PERTURBATION_TRANSLATION);

            final var result = new EuclideanTransformation2D();
            assertTrue(refiner.refine(result));

            assertEquals(transformation.getRotation().getTheta(), result.getRotation().getTheta(),
                    ABSOLUTE_ERROR);
            assertArrayEquals(translation, result.getTranslation(), LARGE_ABSOLUTE_ERROR);
        }
    }

    @Test
    void refine_whenInliersAreColinear_returnsAccurateTranslation()
            throws LockedException, NotReadyException, RefinerException {
        for (final var seed : COLINEAR_SEEDS) {
            final var refined = refineColinear(seed, true);

            assertEquals(refined.expected.getRotation().getTheta(), refined.result.getRotation().getTheta(),
                    ABSOLUTE_ERROR);
            assertArrayEquals(refined.expected.getTranslation(), refined.result.getTranslation(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void refine_whenCovarianceIsKept_returnsThreeByThreeCovariance()
            throws LockedException, NotReadyException, RefinerException {
        final var refined = refineColinear(COLINEAR_SEEDS[0], true);

        final var covariance = refined.refiner.getCovariance();
        assertNotNull(covariance);
        assertEquals(3, covariance.getRows());
        assertEquals(3, covariance.getColumns());
    }

    @Test
    void refine_whenCovarianceIsNotKept_returnsNullCovariance()
            throws LockedException, NotReadyException, RefinerException {
        final var refined = refineColinear(COLINEAR_SEEDS[0], false);

        assertNull(refined.refiner.getCovariance());
        assertArrayEquals(refined.expected.getTranslation(), refined.result.getTranslation(), ABSOLUTE_ERROR);
    }

    private static ColinearRefinement refineColinear(final long seed, final boolean keepCovariance)
            throws LockedException, NotReadyException, RefinerException {
        final var random = new Random(seed);

        final var rotation = new Rotation2D((random.nextDouble() * 2.0 - 1.0) * Math.PI);
        final var translation = new double[]{
                (random.nextDouble() * 2.0 - 1.0) * MAX_RANDOM_VALUE,
                (random.nextDouble() * 2.0 - 1.0) * MAX_RANDOM_VALUE};
        final var transformation = new EuclideanTransformation2D(rotation, translation);

        // inlier points lie on a line
        final var nPoints = MIN_POINTS + random.nextInt(MAX_POINTS - MIN_POINTS);
        final var lineAngle = random.nextDouble() * Math.PI;
        final var cos = Math.cos(lineAngle);
        final var sin = Math.sin(lineAngle);
        final var x0 = (random.nextDouble() * 2.0 - 1.0) * MAX_RANDOM_VALUE;
        final var y0 = (random.nextDouble() * 2.0 - 1.0) * MAX_RANDOM_VALUE;
        final var inputPoints = new ArrayList<Point2D>();
        final var outputPoints = new ArrayList<Point2D>();
        for (var i = 0; i < nPoints; i++) {
            final var s = (random.nextDouble() * 2.0 - 1.0) * MAX_RANDOM_VALUE;
            final var inputPoint = new InhomogeneousPoint2D(x0 + s * cos, y0 + s * sin);
            inputPoints.add(inputPoint);
            outputPoints.add(transformation.transformAndReturnNew(inputPoint));
        }

        final var initialEstimation = new EuclideanTransformation2D(
                new Rotation2D(rotation.getTheta() + PERTURBATION_RADIANS),
                new double[]{translation[0] + PERTURBATION_TRANSLATION, translation[1] - PERTURBATION_TRANSLATION});

        final var inliers = new BitSet(nPoints);
        inliers.set(0, nPoints);
        final var residuals = new double[nPoints];
        for (var i = 0; i < nPoints; i++) {
            residuals[i] = outputPoints.get(i).distanceTo(initialEstimation.transformAndReturnNew(inputPoints.get(i)));
        }

        final var refiner = new EuclideanTransformation2DRefiner(initialEstimation, keepCovariance, inliers,
                residuals, nPoints, inputPoints, outputPoints, PERTURBATION_TRANSLATION);

        final var result = new EuclideanTransformation2D();
        refiner.refine(result);
        return new ColinearRefinement(transformation, result, refiner);
    }

    private static RANSACEuclideanTransformation2DRobustEstimator createRobustEstimator() throws LockedException {
        final var transformation = createTransformation();

        final var randomizer = new UniformRandomizer();

        final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var inputPoints = new ArrayList<Point2D>();
        final var outputPointsWithError = new ArrayList<Point2D>();
        Point2D inputPoint;
        Point2D outputPoint;
        Point2D outputPointWithError;
        final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
        for (var i = 0; i < nPoints; i++) {
            // generate input point
            inputPoint = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            outputPoint = transformation.transformAndReturnNew(inputPoint);

            if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIER) {
                // point is outlier
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                outputPointWithError = new InhomogeneousPoint2D(
                        outputPoint.getInhomX() + errorX, outputPoint.getInhomY() + errorY);
            } else {
                // inlier point (without error)
                outputPointWithError = outputPoint;
            }

            inputPoints.add(inputPoint);
            outputPointsWithError.add(outputPointWithError);
        }

        final var estimator = new RANSACEuclideanTransformation2DRobustEstimator(inputPoints, outputPointsWithError);

        estimator.setThreshold(THRESHOLD);
        estimator.setComputeAndKeepInliersEnabled(true);
        estimator.setComputeAndKeepResidualsEnabled(true);
        estimator.setResultRefined(false);
        estimator.setCovarianceKept(false);

        return estimator;
    }

    private static EuclideanTransformation2D createTransformation() {
        final var randomizer = new UniformRandomizer();

        final var rotation = new Rotation2D(randomizer.nextDouble(
                Utils.convertToRadians(MIN_RANDOM_DEGREES),
                Utils.convertToRadians(MAX_RANDOM_DEGREES)));
        final var translation = new double[EuclideanTransformation2D.NUM_TRANSLATION_COORDS];
        randomizer.fill(translation, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        return new EuclideanTransformation2D(rotation, translation);
    }

    private void reset() {
        refineStart = refineEnd = 0;
    }

    private static void checkLocked(final EuclideanTransformation2DRefiner refiner) {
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

    private record ColinearRefinement(EuclideanTransformation2D expected, EuclideanTransformation2D result,
                                      EuclideanTransformation2DRefiner refiner) {
    }
}
