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
package com.irurueta.geometry.distortion.estimators;

import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.MethodSource;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of the common behaviour of {@link DistortionRobustEstimator}, which does not depend on the robust method.
 */
class DistortionRobustEstimatorTest implements DistortionRobustEstimatorListener {

    private static final DistortionKind KIND = DistortionKind.BROWN_CONRADY_DISTORTION;

    private static final long SEED = 97531L;

    @Override
    public void onEstimateStart(final DistortionRobustEstimator estimator) {
        // no action needed
    }

    @Override
    public void onEstimateEnd(final DistortionRobustEstimator estimator) {
        // no action needed
    }

    @Override
    public void onEstimateNextIteration(final DistortionRobustEstimator estimator, final int iteration) {
        // no action needed
    }

    @Override
    public void onEstimateProgressChange(final DistortionRobustEstimator estimator, final float progress) {
        // no action needed
    }

    @Test
    void constants_whenChecked_haveExpectedValues() {
        assertEquals(RobustEstimatorMethod.PROMEDS, DistortionRobustEstimator.DEFAULT_ROBUST_METHOD);
        assertEquals(0.05f, DistortionRobustEstimator.DEFAULT_PROGRESS_DELTA, 0.0f);
        assertEquals(0.99, DistortionRobustEstimator.DEFAULT_CONFIDENCE, 0.0);
        assertEquals(5000, DistortionRobustEstimator.DEFAULT_MAX_ITERATIONS);
        assertEquals(2, DistortionRobustEstimator.DEFAULT_EXTRA_SUBSET_POINTS);
        assertTrue(DistortionRobustEstimator.DEFAULT_REFINE_RESULT);
        assertFalse(DistortionRobustEstimator.DEFAULT_KEEP_COVARIANCE);
        assertEquals(5e-3, RANSACDistortionRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(5e-3, MSACDistortionRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(5e-3, PROSACDistortionRobustEstimator.DEFAULT_THRESHOLD, 0.0);
        assertEquals(1e-3, LMedSDistortionRobustEstimator.DEFAULT_STOP_THRESHOLD, 0.0);
        assertEquals(1e-3, PROMedSDistortionRobustEstimator.DEFAULT_STOP_THRESHOLD, 0.0);
    }

    @Test
    void create_whenKindOnly_createsDefaultMethod() {
        final var estimator = DistortionRobustEstimator.create(KIND);

        assertInstanceOf(PROMedSDistortionRobustEstimator.class, estimator);
        assertEquals(KIND, estimator.getKind());
    }

    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void create_whenMethod_createsEstimatorOfMethod(final RobustEstimatorMethod method) throws DistortionException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var distorted = data.distortedPoints();
        final var undistorted = data.undistortedPoints();
        final var scores = data.qualityScores();

        final var estimator1 = DistortionRobustEstimator.create(KIND, method);
        assertEquals(method, estimator1.getMethod());
        assertEquals(KIND, estimator1.getKind());
        assertFalse(estimator1.isReady());

        final var estimator2 = DistortionRobustEstimator.create(KIND, distorted, undistorted, method);
        assertEquals(method, estimator2.getMethod());
        assertSame(distorted, estimator2.getDistortedPoints());
        assertSame(undistorted, estimator2.getUndistortedPoints());

        final var estimator3 = DistortionRobustEstimator.create(KIND, distorted, undistorted, scores, method);
        assertEquals(method, estimator3.getMethod());
        assertSame(distorted, estimator3.getDistortedPoints());
        final var usesScores = method == RobustEstimatorMethod.PROSAC || method == RobustEstimatorMethod.PROMEDS;
        if (usesScores) {
            assertSame(scores, estimator3.getQualityScores());
        } else {
            assertNull(estimator3.getQualityScores());
        }
        assertTrue(estimator3.isReady());
    }

    @Test
    void create_whenPointsWithoutMethod_createsDefaultMethod() throws DistortionException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);

        final var estimator1 = DistortionRobustEstimator.create(KIND, data.distortedPoints(),
                data.undistortedPoints());
        assertEquals(DistortionRobustEstimator.DEFAULT_ROBUST_METHOD, estimator1.getMethod());
        assertSame(data.distortedPoints(), estimator1.getDistortedPoints());

        final var estimator2 = DistortionRobustEstimator.create(KIND, data.distortedPoints(),
                data.undistortedPoints(), data.qualityScores());
        assertEquals(DistortionRobustEstimator.DEFAULT_ROBUST_METHOD, estimator2.getMethod());
        assertSame(data.qualityScores(), estimator2.getQualityScores());
        assertTrue(estimator2.isReady());
    }

    @Test
    void create_whenInvalidKind_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DistortionRobustEstimator.create(null));
        assertThrows(IllegalArgumentException.class,
                () -> DistortionRobustEstimator.create(DistortionKind.BROWN_RADIAL_DISTORTION));
        assertThrows(IllegalArgumentException.class, () -> DistortionRobustEstimator.create(
                DistortionKind.BROWN_RADIAL_DISTORTION, RobustEstimatorMethod.RANSAC));
    }

    @ParameterizedTest
    @MethodSource("kinds")
    void getPreliminarySubsetSize_whenKind_isMinimumPlusExtraPoints(final DistortionKind kind) {
        final var estimator = DistortionRobustEstimator.create(kind, RobustEstimatorMethod.RANSAC);

        assertEquals(DistortionEstimator.getMinNumberOfPoints(kind), estimator.getMinNumberOfPoints());
        assertEquals(estimator.getMinNumberOfPoints() + DistortionRobustEstimator.DEFAULT_EXTRA_SUBSET_POINTS,
                estimator.getPreliminarySubsetSize());
    }

    @Test
    void setPreliminarySubsetSize_whenValidAndInvalid_setsOrThrows() throws LockedException {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.RANSAC);
        final var min = estimator.getMinNumberOfPoints();

        estimator.setPreliminarySubsetSize(min);
        assertEquals(min, estimator.getPreliminarySubsetSize());

        estimator.setPreliminarySubsetSize(min + 10);
        assertEquals(min + 10, estimator.getPreliminarySubsetSize());

        assertThrows(IllegalArgumentException.class, () -> estimator.setPreliminarySubsetSize(min - 1));
        assertEquals(min + 10, estimator.getPreliminarySubsetSize());
    }

    @Test
    void setKind_whenValid_changesKindKeepsPointsAndRestoresSubsetSize() throws DistortionException, LockedException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var estimator = DistortionRobustEstimator.create(KIND, data.distortedPoints(),
                data.undistortedPoints(), RobustEstimatorMethod.RANSAC);
        estimator.setPreliminarySubsetSize(20);

        estimator.setKind(DistortionKind.KANNALA_BRANDT_DISTORTION);

        assertEquals(DistortionKind.KANNALA_BRANDT_DISTORTION, estimator.getKind());
        assertSame(data.distortedPoints(), estimator.getDistortedPoints());
        assertSame(data.undistortedPoints(), estimator.getUndistortedPoints());
        assertEquals(DistortionEstimator.getMinNumberOfPoints(DistortionKind.KANNALA_BRANDT_DISTORTION)
                + DistortionRobustEstimator.DEFAULT_EXTRA_SUBSET_POINTS, estimator.getPreliminarySubsetSize());
        assertTrue(estimator.isReady());
    }

    @Test
    void setKind_whenInvalid_throwsIllegalArgumentException() {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.RANSAC);

        assertThrows(IllegalArgumentException.class, () -> estimator.setKind(null));
        assertThrows(IllegalArgumentException.class,
                () -> estimator.setKind(DistortionKind.BROWN_RADIAL_DISTORTION));
        assertEquals(KIND, estimator.getKind());
    }

    @Test
    void setListener_whenValid_setsListener() throws LockedException {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.MSAC);
        assertFalse(estimator.isListenerAvailable());

        estimator.setListener(this);

        assertSame(this, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    @Test
    void setProgressDelta_whenValidAndInvalid_setsOrThrows() throws LockedException {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.MSAC);

        estimator.setProgressDelta(0.5f);
        assertEquals(0.5f, estimator.getProgressDelta(), 0.0f);

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-0.1f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(1.1f));
    }

    @Test
    void setConfidence_whenValidAndInvalid_setsOrThrows() throws LockedException {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.MSAC);

        estimator.setConfidence(0.5);
        assertEquals(0.5, estimator.getConfidence(), 0.0);

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-0.1));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(1.1));
    }

    @Test
    void setMaxIterations_whenValidAndInvalid_setsOrThrows() throws LockedException {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.MSAC);

        estimator.setMaxIterations(10);
        assertEquals(10, estimator.getMaxIterations());

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    @Test
    void setPoints_whenValid_setsPointsAndIsReady() throws DistortionException, LockedException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.RANSAC);
        assertFalse(estimator.arePointsAvailable());

        estimator.setPoints(data.distortedPoints(), data.undistortedPoints());

        assertTrue(estimator.arePointsAvailable());
        assertSame(data.distortedPoints(), estimator.getDistortedPoints());
        assertSame(data.undistortedPoints(), estimator.getUndistortedPoints());
        assertTrue(estimator.isReady());
    }

    @Test
    void setPoints_whenInvalid_throwsIllegalArgumentException() {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.RANSAC);
        final var tooFew = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(null, null));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(tooFew, tooFew));
        assertFalse(estimator.arePointsAvailable());
    }

    @Test
    void isReady_whenFewerPointsThanSubsetSize_isFalse() throws DistortionException, LockedException {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var min = DistortionEstimator.getMinNumberOfPoints(KIND);
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.RANSAC);

        // as many points as the minimum are valid but not enough with the default subset size
        estimator.setPoints(data.distortedPoints().subList(0, min), data.undistortedPoints().subList(0, min));
        assertFalse(estimator.isReady());

        estimator.setPreliminarySubsetSize(min);
        assertTrue(estimator.isReady());
    }

    @Test
    void areValidPoints_whenDifferentCases_returnsExpectedValue() {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.RANSAC);
        final var min = estimator.getMinNumberOfPoints();
        final var enough = pointsOf(min);
        final var tooFew = pointsOf(min - 1);

        assertTrue(estimator.areValidPoints(enough, enough));
        assertFalse(estimator.areValidPoints(tooFew, tooFew));
        assertFalse(estimator.areValidPoints(enough, tooFew));
        assertFalse(estimator.areValidPoints(null, enough));
        assertFalse(estimator.areValidPoints(enough, null));
    }

    @Test
    void setResultRefinedAndCovarianceKept_whenChanged_updatesFlags() throws LockedException {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.RANSAC);
        assertTrue(estimator.isResultRefined());
        assertFalse(estimator.isCovarianceKept());

        estimator.setResultRefined(false);
        estimator.setCovarianceKept(true);

        assertFalse(estimator.isResultRefined());
        assertTrue(estimator.isCovarianceKept());
    }

    @Test
    void getQualityScores_whenMethodDoesNotUseThem_returnsNullAndSetIsIgnored() throws LockedException {
        final var estimator = DistortionRobustEstimator.create(KIND, RobustEstimatorMethod.RANSAC);

        estimator.setQualityScores(new double[10]);

        assertNull(estimator.getQualityScores());
    }

    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class, names = {"RANSAC", "MSAC", "LMEDS"})
    void estimate_whenAllPointsAreOutliersOfAnotherModel_returnsEstimation(final RobustEstimatorMethod method)
            throws Exception {
        // points distorted without noise by a model of another kind are still fitted with some model, and the
        // estimator must not throw because of a failed refinement
        final var data = DistortionRobustTestSupport.generate(DistortionKind.DIVISION_DISTORTION,
                DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var estimator = DistortionRobustEstimator.create(DistortionKind.FIELD_OF_VIEW_DISTORTION,
                data.distortedPoints(), data.undistortedPoints(), method);

        final var result = estimator.estimate();

        assertEquals(DistortionKind.FIELD_OF_VIEW_DISTORTION, result.getKind());
        assertFalse(estimator.isLocked());
    }

    @Test
    void attemptRefine_whenRefinementDoesNotImproveAndCovarianceKept_keepsCovariance() throws Exception {
        // a model that is already the least squares fit of the inliers cannot be improved by the refinement, and the
        // covariance must still be kept, as the radial distortion estimators do
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS, 0.0, SEED);
        final var estimator = new RANSACDistortionRobustEstimator(KIND, data.distortedPoints(),
                data.undistortedPoints());
        estimator.setComputeAndKeepInliersEnabled(true);
        estimator.setComputeAndKeepResidualsEnabled(true);
        estimator.setResultRefined(false);
        estimator.setCovarianceKept(true);
        estimator.estimate();
        assertNull(estimator.getCovariance());

        final var inliers = estimator.getInliersData().getInliers();
        final var distorted = new ArrayList<Point2D>();
        final var undistorted = new ArrayList<Point2D>();
        for (var i = inliers.nextSetBit(0); i >= 0; i = inliers.nextSetBit(i + 1)) {
            distorted.add(data.distortedPoints().get(i));
            undistorted.add(data.undistortedPoints().get(i));
        }
        final var leastSquares = new LMSEDistortionEstimator(KIND, distorted, undistorted).estimate();
        estimator.setResultRefined(true);

        final var result = estimator.attemptRefine(leastSquares);

        assertSame(leastSquares, result);
        final var covariance = estimator.getCovariance();
        assertNotNull(covariance);
        assertEquals(KIND.getNumParameters(), covariance.getRows());
        assertEquals(KIND.getNumParameters(), covariance.getColumns());
    }

    @ParameterizedTest
    @EnumSource(value = RobustEstimatorMethod.class)
    void getInliersData_whenResultIsRefined_matchesReturnedDistortion(final RobustEstimatorMethod method)
            throws Exception {
        final var data = DistortionRobustTestSupport.generate(KIND, DistortionRobustTestSupport.NUM_POINTS,
                DistortionRobustTestSupport.NOISE, SEED);
        final var estimator = DistortionRobustEstimator.create(KIND, data.distortedPoints(), data.undistortedPoints(),
                data.qualityScores(), method);

        final var result = estimator.estimate();

        final var inliersData = estimator.getInliersData();
        final var inliers = inliersData.getInliers();
        final var residuals = inliersData.getResiduals();
        assertEquals(inliers.cardinality(), inliersData.getNumInliers());
        assertEquals(DistortionRobustTestSupport.NUM_POINTS, residuals.length);
        var maxInlier = 0.0;
        var minOutlier = Double.MAX_VALUE;
        final var predicted = Point2D.create();
        for (var i = 0; i < residuals.length; i++) {
            result.distort(data.undistortedPoints().get(i), predicted);
            assertEquals(predicted.distanceTo(data.distortedPoints().get(i)), residuals[i], 1e-12);
            if (inliers.get(i)) {
                maxInlier = Math.max(maxInlier, residuals[i]);
            } else {
                minOutlier = Math.min(minOutlier, residuals[i]);
            }
        }
        assertTrue(maxInlier < minOutlier);
    }

    private static DistortionKind[] kinds() {
        return DistortionTestData.kinds();
    }

    private static List<Point2D> pointsOf(final int n) {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < n; i++) {
            points.add(new com.irurueta.geometry.InhomogeneousPoint2D(i, i));
        }
        return points;
    }
}
