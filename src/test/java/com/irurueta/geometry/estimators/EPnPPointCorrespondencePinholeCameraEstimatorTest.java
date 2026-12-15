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
package com.irurueta.geometry.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.DecomposerException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.NoConvergenceException;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.geometry.*;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class EPnPPointCorrespondencePinholeCameraEstimatorTest implements PinholeCameraEstimatorListener {

    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final double MIN_RANDOM_VALUE = 50.0;
    private static final double MAX_RANDOM_VALUE = 100.0;

    private static final double MIN_FOCAL_LENGTH = 110.0;
    private static final double MAX_FOCAL_LENGTH = 130.0;

    private static final double MIN_SKEWNESS = -0.001;
    private static final double MAX_SKEWNESS = 0.001;

    private static final double MIN_PRINCIPAL_POINT = 90.0;
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    private static final double MIN_ANGLE_DEGREES = 10.0;
    private static final double MAX_ANGLE_DEGREES = 15.0;

    private static final int N_POINTS = 6;

    private static final int TIMES = 100;

    private static final double ERROR_STD = 1e-5;

    private static final long PLANAR_REGRESSION_SEED = 42L;
    private static final int PLANAR_REGRESSION_TIMES = 50;
    private static final int PLANAR_REGRESSION_POINTS = 20;
    private static final double PLANAR_REGRESSION_CENTER_ERROR = 1e-3;

    private static final long PLANARITY_SEED = 7L;

    private static final long LOCK_SCENE_SEED = 11L;
    private static final int PLANARITY_POINTS = 30;

    private int estimateStart;
    private int estimateEnd;
    private int estimationProgressChange;

    @Override
    public void onEstimateStart(final PinholeCameraEstimator estimator) {
        estimateStart++;
        checkIsLocked((EPnPPointCorrespondencePinholeCameraEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final PinholeCameraEstimator estimator) {
        estimateEnd++;
        checkIsLocked((EPnPPointCorrespondencePinholeCameraEstimator) estimator);
    }

    @Override
    public void onEstimationProgressChange(final PinholeCameraEstimator estimator, final float progress) {
        estimationProgressChange++;
        checkIsLocked((EPnPPointCorrespondencePinholeCameraEstimator) estimator);
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(6, PointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES);
        assertTrue(PointCorrespondencePinholeCameraEstimator.DEFAULT_NORMALIZE_POINT_CORRESPONDENCES);
        assertEquals(1e-8, PointCorrespondencePinholeCameraEstimator.EPS, 0.0);
        assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED);
        assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION2_ALLOWED);
        assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION3_ALLOWED);
        assertEquals(1e13, EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD, 0.0);
    }

    @Test
    void constructor_whenValidAndInvalidArguments_initializesEstimatorOrThrows() throws WrongListSizesException, NotAvailableException {

        // testing constructor without parameters
        var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check correctness
        assertEquals(PinholeCameraEstimatorType.EPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.arePointCorrespondencesNormalized());
        assertThrows(NotAvailableException.class, estimator::getPoints2D);
        assertThrows(NotAvailableException.class, estimator::getPoints3D);
        assertNull(estimator.getListener());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE,
                estimator.getSuggestedSkewnessValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
        assertNull(estimator.getSuggestedPrincipalPointValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
        assertNull(estimator.getSuggestedRotationValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
        assertNull(estimator.getSuggestedCenterValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);
        assertTrue(estimator.isPlanarConfigurationAllowed());
        assertTrue(estimator.isNullspaceDimension2Allowed());
        assertTrue(estimator.isNullspaceDimension3Allowed());
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertNull(estimator.getIntrinsic());
        assertFalse(estimator.isPlanar());

        // test estimate with listener
        estimator = new EPnPPointCorrespondencePinholeCameraEstimator(this);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.EPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.arePointCorrespondencesNormalized());
        assertThrows(NotAvailableException.class, estimator::getPoints2D);
        assertThrows(NotAvailableException.class, estimator::getPoints3D);
        assertSame(this, estimator.getListener());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE, estimator.getSuggestedSkewnessValue(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
        assertNull(estimator.getSuggestedPrincipalPointValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
        assertNull(estimator.getSuggestedRotationValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
        assertNull(estimator.getSuggestedCenterValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);
        assertTrue(estimator.isPlanarConfigurationAllowed());
        assertTrue(estimator.isNullspaceDimension2Allowed());
        assertTrue(estimator.isNullspaceDimension3Allowed());
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertNull(estimator.getIntrinsic());
        assertFalse(estimator.isPlanar());

        // testing constructor with lists
        final var randomizer = new UniformRandomizer();
        final var points3D = new ArrayList<Point3D>(N_POINTS);
        final var points2D = new ArrayList<Point2D>(N_POINTS);
        for (var i = 0; i < N_POINTS; i++) {
            points3D.add(new HomogeneousPoint3D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            points2D.add(new HomogeneousPoint2D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
        }

        estimator = new EPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.EPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.arePointCorrespondencesNormalized());
        assertEquals(points2D, estimator.getPoints2D());
        assertEquals(points3D, estimator.getPoints3D());
        assertNull(estimator.getListener());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE, estimator.getSuggestedSkewnessValue(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
        assertNull(estimator.getSuggestedPrincipalPointValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
        assertNull(estimator.getSuggestedRotationValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
        assertNull(estimator.getSuggestedCenterValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);
        assertTrue(estimator.isPlanarConfigurationAllowed());
        assertTrue(estimator.isNullspaceDimension2Allowed());
        assertTrue(estimator.isNullspaceDimension3Allowed());
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertNull(estimator.getIntrinsic());
        assertFalse(estimator.isPlanar());

        // Force WrongListSizesException
        final var wrong3D = new ArrayList<Point3D>();
        final var wrong2D = new ArrayList<Point2D>();
        assertThrows(WrongListSizesException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(wrong3D,
                points2D));
        assertThrows(WrongListSizesException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(points3D,
                wrong2D));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                null, points2D));
        assertThrows(IllegalArgumentException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                points3D, null));

        // testing constructor with lists and listener
        estimator = new EPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.EPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.arePointCorrespondencesNormalized());
        assertEquals(points2D, estimator.getPoints2D());
        assertEquals(points3D, estimator.getPoints3D());
        assertSame(this, estimator.getListener());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE,
                estimator.getSuggestedSkewnessValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
        assertNull(estimator.getSuggestedPrincipalPointValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
        assertNull(estimator.getSuggestedRotationValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
        assertNull(estimator.getSuggestedCenterValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);
        assertTrue(estimator.isPlanarConfigurationAllowed());
        assertTrue(estimator.isNullspaceDimension2Allowed());
        assertTrue(estimator.isNullspaceDimension3Allowed());
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertNull(estimator.getIntrinsic());
        assertFalse(estimator.isPlanar());

        // Force WrongListSizesException
        final var wrong3Db = new ArrayList<Point3D>();
        final var wrong2Db = new ArrayList<Point2D>();
        assertThrows(WrongListSizesException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                wrong3Db, points2D, this));
        assertThrows(WrongListSizesException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                points3D, wrong2Db, this));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                null, points2D, this));
        assertThrows(IllegalArgumentException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                points3D, null, this));

        // test constructor with intrinsics
        final var intrinsic = new PinholeCameraIntrinsicParameters();
        estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.EPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.arePointCorrespondencesNormalized());
        assertThrows(NotAvailableException.class, estimator::getPoints2D);
        assertThrows(NotAvailableException.class, estimator::getPoints3D);
        assertNull(estimator.getListener());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE, estimator.getSuggestedSkewnessValue(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
        assertNull(estimator.getSuggestedPrincipalPointValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
        assertNull(estimator.getSuggestedRotationValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
        assertNull(estimator.getSuggestedCenterValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);
        assertTrue(estimator.isPlanarConfigurationAllowed());
        assertTrue(estimator.isNullspaceDimension2Allowed());
        assertTrue(estimator.isNullspaceDimension3Allowed());
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertSame(intrinsic, estimator.getIntrinsic());
        assertFalse(estimator.isPlanar());

        // test constructor with intrinsics and listener
        estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, this);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.EPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.arePointCorrespondencesNormalized());
        assertThrows(NotAvailableException.class, estimator::getPoints2D);
        assertThrows(NotAvailableException.class, estimator::getPoints3D);
        assertSame(estimator.getListener(), this);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE, estimator.getSuggestedSkewnessValue(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
        assertNull(estimator.getSuggestedPrincipalPointValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
        assertNull(estimator.getSuggestedRotationValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
        assertNull(estimator.getSuggestedCenterValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);
        assertTrue(estimator.isPlanarConfigurationAllowed());
        assertTrue(estimator.isNullspaceDimension2Allowed());
        assertTrue(estimator.isNullspaceDimension3Allowed());
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertSame(intrinsic, estimator.getIntrinsic());
        assertFalse(estimator.isPlanar());

        // test constructor with intrinsics and points
        estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.EPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.arePointCorrespondencesNormalized());
        assertEquals(points2D, estimator.getPoints2D());
        assertEquals(points3D, estimator.getPoints3D());
        assertNull(estimator.getListener());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE, estimator.getSuggestedSkewnessValue(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
        assertNull(estimator.getSuggestedPrincipalPointValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
        assertNull(estimator.getSuggestedRotationValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
        assertNull(estimator.getSuggestedCenterValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);
        assertTrue(estimator.isPlanarConfigurationAllowed());
        assertTrue(estimator.isNullspaceDimension2Allowed());
        assertTrue(estimator.isNullspaceDimension3Allowed());
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertSame(intrinsic, estimator.getIntrinsic());
        assertFalse(estimator.isPlanar());

        // Force WrongListSizesException
        assertThrows(WrongListSizesException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                intrinsic, wrong3D, points2D));
        assertThrows(WrongListSizesException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                intrinsic, points3D, wrong2D));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                intrinsic, null, points2D));
        assertThrows(IllegalArgumentException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                intrinsic, points3D, null));

        // test constructor with intrinsics and points
        estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D, this);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.EPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.arePointCorrespondencesNormalized());
        assertEquals(points2D, estimator.getPoints2D());
        assertEquals(points3D, estimator.getPoints3D());
        assertSame(this, estimator.getListener());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE, estimator.getSuggestedSkewnessValue(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
        assertNull(estimator.getSuggestedPrincipalPointValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
        assertNull(estimator.getSuggestedRotationValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
        assertNull(estimator.getSuggestedCenterValue());
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);
        assertTrue(estimator.isPlanarConfigurationAllowed());
        assertTrue(estimator.isNullspaceDimension2Allowed());
        assertTrue(estimator.isNullspaceDimension3Allowed());
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertSame(intrinsic, estimator.getIntrinsic());
        assertFalse(estimator.isPlanar());

        // Force WrongListSizesException
        assertThrows(WrongListSizesException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic,
                wrong3D, points2D, this));
        assertThrows(WrongListSizesException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                intrinsic, points3D, wrong2D, this));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic,
                null, points2D, this));
        assertThrows(IllegalArgumentException.class, () -> new EPnPPointCorrespondencePinholeCameraEstimator(
                intrinsic, points3D, null, this));
    }

    @Test
    void setPointCorrespondencesNormalized_whenToggled_arePointCorrespondencesNormalizedReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        assertFalse(estimator.arePointCorrespondencesNormalized());

        // check it can't be enabled
        estimator.setPointCorrespondencesNormalized(true);

        assertFalse(estimator.arePointCorrespondencesNormalized());
    }

    @Test
    void setLists_whenValidAndInvalid_updatesListsAndReadinessOrThrows() throws LockedException, IllegalArgumentException,
            WrongListSizesException, NotAvailableException {

        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check that lists are not available
        assertFalse(estimator.areListsAvailable());
        assertFalse(estimator.isReady());
        assertThrows(NotAvailableException.class, estimator::getPoints2D);
        assertThrows(NotAvailableException.class, () -> estimator.getPoints3D());

        final var randomizer = new UniformRandomizer();
        final var points3D = new ArrayList<Point3D>(N_POINTS);
        final var points2D = new ArrayList<Point2D>(N_POINTS);
        for (var i = 0; i < N_POINTS; i++) {
            points3D.add(new HomogeneousPoint3D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            points2D.add(new HomogeneousPoint2D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
        }

        // set lists
        assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

        estimator.setLists(points3D, points2D);

        // check correctness
        assertEquals(points3D, estimator.getPoints3D());
        assertEquals(points2D, estimator.getPoints2D());
        assertTrue(estimator.areListsAvailable());
        assertFalse(estimator.isReady());

        // Force WrongListSizesException
        final var wrong3D = new ArrayList<Point3D>();
        final var wrong2D = new ArrayList<Point2D>();
        assertFalse(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(wrong3D, points2D));
        assertThrows(WrongListSizesException.class, () -> estimator.setLists(wrong3D, points2D));
        assertFalse(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, wrong2D));
        assertThrows(WrongListSizesException.class, () -> estimator.setLists(points3D, wrong2D));

        // Force IllegalArgumentException
        assertFalse(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(null, points2D));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLists(null, points2D));
        assertFalse(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, null));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLists(points3D, null));
    }

    @Test
    void setListener_whenSet_getListenerReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        assertNull(estimator.getListener());

        // set listener
        estimator.setListener(this);

        // check correctness
        assertSame(this, estimator.getListener());
    }

    @Test
    void setSuggestSkewnessValueEnabled_whenToggled_isSuggestSkewnessValueEnabledReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());

        // set new value
        estimator.setSuggestSkewnessValueEnabled(!PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED,
                estimator.isSuggestSkewnessValueEnabled());
    }

    @Test
    void setSuggestedSkewnessValue_whenValid_getSuggestedSkewnessValueReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE, estimator.getSuggestedSkewnessValue(),
                0.0);

        // set new value
        estimator.setSuggestedSkewnessValue(1e-3);

        // check correctness
        assertEquals(1e-3, estimator.getSuggestedSkewnessValue(), 0.0);
    }

    @Test
    void setSuggestHorizontalFocalLengthEnabled_whenToggled_isSuggestHorizontalFocalLengthEnabledReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());

        // set new value
        estimator.setSuggestHorizontalFocalLengthEnabled(
                !PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestHorizontalFocalLengthEnabled());
    }

    @Test
    void setSuggestedHorizontalFocalLengthValue_whenValid_getSuggestedHorizontalFocalLengthValueReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);

        // set new value
        estimator.setSuggestedHorizontalFocalLengthValue(100.0);

        // check correctness
        assertEquals(100.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
    }

    @Test
    void setSuggestVerticalFocalLengthEnabled_whenToggled_isSuggestVerticalFocalLengthEnabledReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());

        // set new value
        estimator.setSuggestVerticalFocalLengthEnabled(
                !PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                estimator.isSuggestVerticalFocalLengthEnabled());
    }

    @Test
    void setSuggestedVerticalFocalLengthValue_whenValid_getSuggestedVerticalFocalLengthValueReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);

        // set new value
        estimator.setSuggestedVerticalFocalLengthValue(100.0);

        // check correctness
        assertEquals(100.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
    }

    @Test
    void setSuggestAspectRatioEnabled_whenToggled_isSuggestAspectRatioEnabledReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());

        // set new value
        estimator.setSuggestAspectRatioEnabled(!PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED,
                estimator.isSuggestAspectRatioEnabled());
    }

    @Test
    void setSuggestedAspectRatioValue_whenValid_getSuggestedAspectRatioValueReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE,
                estimator.getSuggestedAspectRatioValue(), 0.0);

        // set new value
        estimator.setSuggestedAspectRatioValue(-1.0);

        // check correctness
        assertEquals(-1.0, estimator.getSuggestedAspectRatioValue(), 0.0);
    }

    @Test
    void setSuggestPrincipalPointEnabled_whenToggled_isSuggestPrincipalPointEnabledReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());

        // set new value
        estimator.setSuggestPrincipalPointEnabled(!PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED,
                estimator.isSuggestPrincipalPointEnabled());
    }

    @Test
    void setSuggestedPrincipalPointValue_whenValid_getSuggestedPrincipalPointValueReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertNull(estimator.getSuggestedPrincipalPointValue());

        // set new value
        final var principalPoint = new InhomogeneousPoint2D();
        estimator.setSuggestedPrincipalPointValue(principalPoint);

        // check correctness
        assertSame(principalPoint, estimator.getSuggestedPrincipalPointValue());
    }

    @Test
    void setSuggestRotationEnabled_whenToggled_isSuggestRotationEnabledReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());

        // set new value
        estimator.setSuggestRotationEnabled(!PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
    }

    @Test
    void setSuggestedRotationValue_whenValid_getSuggestedRotationValueReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertNull(estimator.getSuggestedRotationValue());

        // set new value
        final var q = new Quaternion();
        estimator.setSuggestedRotationValue(q);

        // check correctness
        assertSame(q, estimator.getSuggestedRotationValue());
    }

    @Test
    void setSuggestCenterEnabled_whenToggled_isSuggestCenterEnabledReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());

        // set new value
        estimator.setSuggestCenterEnabled(!PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
    }

    @Test
    void setSuggestedCenterValue_whenValid_getSuggestedCenterValueReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertNull(estimator.getSuggestedCenterValue());

        // set new value
        final var center = new InhomogeneousPoint3D();
        estimator.setSuggestedCenterValue(center);

        // check correctness
        assertSame(center, estimator.getSuggestedCenterValue());
    }

    @Test
    void setMinSuggestionWeight_whenValid_getMinSuggestionWeightReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);

        // set new value
        estimator.setMinSuggestionWeight(1.0);

        // check correctness
        assertEquals(1.0, estimator.getMinSuggestionWeight(), 0.0);
    }

    @Test
    void setMaxSuggestionWeight_whenValid_getMaxSuggestionWeightReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);

        // set new value
        estimator.setMaxSuggestionWeight(1.0);

        // check correctness
        assertEquals(1.0, estimator.getMaxSuggestionWeight(), 0.0);
    }

    @Test
    void setMinMaxSuggestionWeight_whenValidAndInvalid_updatesBothWeightsOrThrows() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT, estimator.getMinSuggestionWeight(),
                0.0);
        assertEquals(PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT, estimator.getMaxSuggestionWeight(),
                0.0);

        // set new value
        estimator.setMinMaxSuggestionWeight(10.0, 20.0);

        // check correctness
        assertEquals(10.0, estimator.getMinSuggestionWeight(), 0.0);
        assertEquals(20.0, estimator.getMaxSuggestionWeight(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setMinMaxSuggestionWeight(10.0, 10.0));
    }

    @Test
    void setSuggestionWeightStep_whenValidAndInvalid_getSuggestionWeightStepReturnsSameValueAndInvalidThrows() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP, estimator.getSuggestionWeightStep(),
                0.0);

        // set new value
        estimator.setSuggestionWeightStep(1.0);

        // check correctness
        assertEquals(1.0, estimator.getSuggestionWeightStep(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> estimator.setSuggestionWeightStep(0.0));
    }

    @Test
    void setPlanarConfigurationAllowed_whenToggled_isPlanarConfigurationAllowedReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED,
                estimator.isPlanarConfigurationAllowed());

        // set new value
        estimator.setPlanarConfigurationAllowed(
                !EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED);

        // check correctness
        assertEquals(!EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED,
                estimator.isPlanarConfigurationAllowed());
    }

    @Test
    void setNullspaceDimension2Allowed_whenToggled_isNullspaceDimension2AllowedReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION2_ALLOWED,
                estimator.isNullspaceDimension2Allowed());

        // set new value
        estimator.setNullspaceDimension2Allowed(
                !EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION2_ALLOWED);

        // check correctness
        assertEquals(!EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION2_ALLOWED,
                estimator.isNullspaceDimension2Allowed());
    }

    @Test
    void setNullspaceDimension3Allowed_whenToggled_isNullspaceDimension3AllowedReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION3_ALLOWED,
                estimator.isNullspaceDimension3Allowed());

        // set new value
        estimator.setNullspaceDimension3Allowed(
                !EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION3_ALLOWED);

        // check correctness
        assertEquals(!EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION3_ALLOWED,
                estimator.isNullspaceDimension3Allowed());
    }

    @Test
    void setPlanarThreshold_whenValid_getPlanarThresholdReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check correctness
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);

        // set new value
        estimator.setPlanarThreshold(1e-3);

        // check correctness
        assertEquals(1e-3, estimator.getPlanarThreshold(), 0.0);
    }

    @Test
    void setIntrinsic_whenValid_getIntrinsicReturnsSameValue() throws LockedException {
        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertNull(estimator.getIntrinsic());

        // set new value
        final var intrinsic = new PinholeCameraIntrinsicParameters();
        estimator.setIntrinsic(intrinsic);

        // check correctness
        assertSame(intrinsic, estimator.getIntrinsic());
    }

    @Test
    void estimate_whenGeneralConfigurationAndNoSuggestion_returnsEstimatedPinholeCamera() throws WrongListSizesException, LockedException, NotReadyException,
            CameraException, NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create rotation parameters
            final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new Quaternion(roll, pitch, yaw);
            rotation.normalize();

            // create camera center
            final var cameraCenterArray = new double[3];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // instantiate camera
            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);

            // normalize the camera to improve accuracy
            camera.normalize();

            final var nPoints = EPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                final var point3D = new InhomogeneousPoint3D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D,
                    this);

            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());

            reset();

            final PinholeCamera estimatedCamera;
            try {
                estimatedCamera = estimator.estimate();
            } catch (final PinholeCameraEstimatorException e) {
                continue;
            }

            assertFalse(estimator.isPlanar());
            assertFalse(estimator.isLocked());
            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertEquals(0, estimationProgressChange);

            assertNotNull(estimatedCamera);

            // decompose estimated camera and check its parameters
            estimatedCamera.decompose();

            // Comparing camera intrinsic parameters
            final var estimatedIntrinsic = estimatedCamera.getIntrinsicParameters();

            assertEquals(horizontalFocalLength, estimatedIntrinsic.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(verticalFocalLength, estimatedIntrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(skewness, estimatedIntrinsic.getSkewness(), ABSOLUTE_ERROR);

            // comparing estimated camera center
            final var estimatedCameraCenter = estimatedCamera.getCameraCenter();
            if (!cameraCenter.equals(estimatedCameraCenter, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(cameraCenter.equals(estimatedCameraCenter, ABSOLUTE_ERROR));

            // comparing estimated rotation
            final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedRotation.normalize();

            final var rotMatrix = rotation.asInhomogeneousMatrix();
            final var estimatedRotMatrix = estimatedRotation.asInhomogeneousMatrix();

            assertEquals(rotation.getA(), estimatedRotation.getA(), ABSOLUTE_ERROR);
            assertEquals(rotation.getB(), estimatedRotation.getB(), ABSOLUTE_ERROR);
            assertEquals(rotation.getC(), estimatedRotation.getC(), ABSOLUTE_ERROR);
            assertEquals(rotation.getD(), estimatedRotation.getD(), ABSOLUTE_ERROR);

            assertTrue(rotMatrix.equals(estimatedRotMatrix, ABSOLUTE_ERROR));

            // project original points using estimated camera
            final var estimatedPoints2D = estimatedCamera.project(points3D);

            // check that points2D and estimated points2D are equal
            for (var i = 0; i < nPoints; i++) {
                final var point2D = points2D.get(i);
                final var estimatedPoint2D = estimatedPoints2D.get(i);

                assertTrue(point2D.equals(estimatedPoint2D, ABSOLUTE_ERROR));
            }

            numValid++;

            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenPlanarConfigurationAndNoSuggestion_returnsEstimatedPinholeCamera() throws WrongListSizesException, LockedException, NotReadyException,
            CameraException, NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create rotation parameters
            final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new Quaternion(roll, pitch, yaw);
            rotation.normalize();

            // create camera center
            final var cameraCenterArray = new double[3];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // instantiate camera
            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);

            // normalize the camera to improve accuracy
            camera.normalize();

            // generate plane parallel to the camera's principal plane and
            // located at certain distance from it.
            final var principalAxis = camera.getPrincipalAxisArray();
            final var depth = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var centroid = new InhomogeneousPoint3D(
                    cameraCenter.getInhomX() + depth * principalAxis[0],
                    cameraCenter.getInhomY() + depth * principalAxis[1],
                    cameraCenter.getInhomZ() + depth * principalAxis[2]);
            assertTrue(camera.isPointInFrontOfCamera(centroid));

            final var plane = new Plane(centroid, principalAxis);

            final var nPoints = EPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var a = plane.getA();
            final var b = plane.getB();
            final var c = plane.getC();
            final var d = plane.getD();

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                // get a random point belonging to the plane
                // a*x + b*y + c*z + d*w = 0
                // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                final double homX;
                final double homY;
                final var homW = 1.0;
                final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                if (Math.abs(b) > ABSOLUTE_ERROR) {
                    homX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    homY = -(a * homX + c * homZ + d * homW) / b;
                } else {
                    homY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    homX = -(b * homY + c * homZ + d * homW) / a;
                }

                final var point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                assertTrue(plane.isLocus(point3D));
                assertTrue(camera.isPointInFrontOfCamera(point3D));

                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D,
                    this);

            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());

            reset();

            final PinholeCamera estimatedCamera;
            try {
                estimatedCamera = estimator.estimate();
            } catch (final PinholeCameraEstimatorException e) {
                continue;
            }

            if (!estimator.isPlanar()) {
                continue;
            }
            assertTrue(estimator.isPlanar());
            assertFalse(estimator.isLocked());
            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertEquals(0, estimationProgressChange);

            assertNotNull(estimatedCamera);

            // decompose estimated camera and check its parameters
            estimatedCamera.decompose();

            // Comparing camera intrinsic parameters
            final var estimatedIntrinsic = estimatedCamera.getIntrinsicParameters();

            assertEquals(horizontalFocalLength, estimatedIntrinsic.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(verticalFocalLength, estimatedIntrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(skewness, estimatedIntrinsic.getSkewness(), ABSOLUTE_ERROR);

            // comparing estimated camera center
            final var estimatedCameraCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
            if (!cameraCenter.equals(estimatedCameraCenter, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(cameraCenter.equals(estimatedCameraCenter, ABSOLUTE_ERROR));

            // comparing estimated rotation
            final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedRotation.normalize();

            final var rotMatrix = rotation.asInhomogeneousMatrix();
            final var estimatedRotMatrix = estimatedRotation.asInhomogeneousMatrix();

            assertEquals(rotation.getA(), estimatedRotation.getA(), ABSOLUTE_ERROR);
            assertEquals(rotation.getB(), estimatedRotation.getB(), ABSOLUTE_ERROR);
            assertEquals(rotation.getC(), estimatedRotation.getC(), ABSOLUTE_ERROR);
            assertEquals(rotation.getD(), estimatedRotation.getD(), ABSOLUTE_ERROR);

            assertTrue(rotMatrix.equals(estimatedRotMatrix, ABSOLUTE_ERROR));

            // project original points using estimated camera
            final var estimatedPoints2D = estimatedCamera.project(points3D);

            // check that points2D and estimated points2D are equal
            for (var i = 0; i < nPoints; i++) {
                final var point2D = points2D.get(i);
                final var estimatedPoint2D = estimatedPoints2D.get(i);

                assertTrue(point2D.equals(estimatedPoint2D, ABSOLUTE_ERROR));
            }

            numValid++;

            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Regression test: for planar configurations EPnP finds both a pose and
     * its mirrored pose (with every point behind the camera), which have the
     * same re-projection error. The estimator must always return the pose
     * that has the points in front of the camera, so that the estimated camera
     * center is not reflected across the plane (which previously happened in
     * about half of the estimations and made robust estimator tests fail
     * randomly).
     *
     * @throws GeometryException if a camera operation fails (never happens).
     * @throws LockedException   never happens.
     * @throws NotReadyException never happens.
     */
    @Test
    void estimate_whenPlanarPoints_returnsSolutionInFrontOfCamera() throws GeometryException, LockedException,
            NotReadyException {
        final var randomizer = new UniformRandomizer(new Random(PLANAR_REGRESSION_SEED));
        var numPlanar = 0;
        for (var t = 0; t < PLANAR_REGRESSION_TIMES; t++) {
            final var intrinsic = new PinholeCameraIntrinsicParameters(
                    randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH),
                    randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH),
                    randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT),
                    randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT),
                    randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS));
            final var rotation = new Quaternion(
                    Math.toRadians(randomizer.nextDouble(-180.0, 180.0)),
                    Math.toRadians(randomizer.nextDouble(-90.0, 90.0)),
                    Math.toRadians(randomizer.nextDouble(-180.0, 180.0)));
            rotation.normalize();
            final var cameraCenterArray = new double[3];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);
            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
            camera.normalize();

            // points on a plane parallel to the principal plane of the camera, in front of it
            final var principalAxis = camera.getPrincipalAxisArray();
            final var depth = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var points3D = new ArrayList<Point3D>();
            final var u = new double[3];
            final var v = new double[3];
            // two directions spanning the plane
            final var helper = Math.abs(principalAxis[0]) < 0.9 ? new double[]{1.0, 0.0, 0.0}
                    : new double[]{0.0, 1.0, 0.0};
            cross(principalAxis, helper, u);
            cross(principalAxis, u, v);
            for (var i = 0; i < PLANAR_REGRESSION_POINTS; i++) {
                final var su = randomizer.nextDouble(-depth / 2.0, depth / 2.0);
                final var sv = randomizer.nextDouble(-depth / 2.0, depth / 2.0);
                final var point = new InhomogeneousPoint3D(
                        cameraCenter.getInhomX() + depth * principalAxis[0] + su * u[0] + sv * v[0],
                        cameraCenter.getInhomY() + depth * principalAxis[1] + su * u[1] + sv * v[1],
                        cameraCenter.getInhomZ() + depth * principalAxis[2] + su * u[2] + sv * v[2]);
                assertTrue(camera.isPointInFrontOfCamera(point));
                points3D.add(point);
            }
            final var points2D = camera.project(points3D);

            final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D);
            final var estimatedCamera = estimator.estimate();
            assertTrue(estimator.isPlanar());
            numPlanar++;

            // the mirrored pose would be 2 * depth away from the true center
            final var estimatedCameraCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
            assertEquals(0.0, cameraCenter.distanceTo(estimatedCameraCenter), PLANAR_REGRESSION_CENTER_ERROR);
            for (final var point : points3D) {
                assertTrue(estimatedCamera.isPointInFrontOfCamera(point));
            }
        }
        // all scenes are exactly planar and must be detected as such
        assertEquals(PLANAR_REGRESSION_TIMES, numPlanar);
    }

    @Test
    void estimate_whenExactlyPlanarPointsFarFromOrigin_isPlanarReturnsTrue() throws GeometryException,
            LockedException, NotReadyException {
        // the SVD only resolves the smallest singular value up to about 1e-12 * s[0], which is coarser
        // than s[0] / planarThreshold, regardless of the distance of the points to the origin
        for (final var shift : new double[]{1e3, 3e3, 1e4}) {
            final var estimator = createPlanarityEstimator(shift, 1.0, 0.0, true);
            estimator.estimate();
            assertTrue(estimator.isPlanar());
        }
    }

    @Test
    void estimate_whenNonPlanarPoints_isPlanarReturnsFalse() throws GeometryException, LockedException,
            NotReadyException {
        // small magnitude: out of plane offset (1e-3 relative to the spread) is above the noise floor
        final var small = createPlanarityEstimator(0.0, 1.0, 1e-3, true);
        small.estimate();
        assertFalse(small.isPlanar());

        // large magnitude: offset is above the noise floor
        final var large = createPlanarityEstimator(1e3, 1.0, 0.1, true);
        large.estimate();
        assertFalse(large.isPlanar());
    }

    @Test
    void estimate_whenCloudIsSlightlyNonPlanar_isDetectedAsGeneral() throws GeometryException, LockedException,
            NotReadyException {
        // out of plane variance of about 7e-13 relative to s[0]: above the SVD noise (about 1e-14) but
        // below the old noise floor (1e-11), hence general with the default threshold (1e13)
        for (final var shift : new double[]{0.0, 1e3}) {
            final var estimator = createPlanarityEstimator(shift, 1.0, 1e-6, true);
            assertEquals(1e13, estimator.getPlanarThreshold(), 0.0);
            estimator.estimate();
            assertFalse(estimator.isPlanar());
        }
    }

    @Test
    void setPlanarThreshold_whenTightenedBeyondOldNoiseFloor_rejectsCloudPreviouslyPlanar() throws GeometryException,
            LockedException, AlgebraException {
        for (final var shift : new double[]{0.0, 1e3}) {
            // out of plane variance of about 7e-13 relative to s[0]: planar with the old floor (1e-11)
            final var estimator = createPlanarityEstimator(shift, 1.0, 1e-6, true);

            estimator.setPlanarThreshold(1e11);
            estimator.computeWorldControlPointsAndPointConfiguration();
            assertTrue(estimator.isPlanar());

            estimator.setPlanarThreshold(1e13);
            estimator.computeWorldControlPointsAndPointConfiguration();
            assertFalse(estimator.isPlanar());

            estimator.setPlanarThreshold(1e14);
            estimator.computeWorldControlPointsAndPointConfiguration();
            assertFalse(estimator.isPlanar());

            // out of plane variance of about 3.2e-14 relative to s[0] (geometric middle of 1e-14 and 1e-13):
            // planar for 1e13 but not for 1e14. The ratio is checked first, so that a change of the seeded
            // data fails here, clearly, instead of flipping the classification below
            final var thinner = createPlanarityEstimator(shift, 1.0, 2.25e-7, true);
            final var ratio = relativeOutOfPlaneVariance(thinner);
            assertTrue(ratio > 2e-14 && ratio < 5e-14, "unexpected s2 / s0 ratio: " + ratio);
            thinner.setPlanarThreshold(1e13);
            thinner.computeWorldControlPointsAndPointConfiguration();
            assertTrue(thinner.isPlanar());

            thinner.setPlanarThreshold(1e14);
            thinner.computeWorldControlPointsAndPointConfiguration();
            assertFalse(thinner.isPlanar());
        }
    }

    @Test
    void computeWorldControlPointsAndPointConfiguration_whenPointsFarFromOrigin_isPlanarOnlyForFlatPoints() throws GeometryException,
            LockedException, AlgebraException {
        // the noise floor must not grow with the distance to the origin: clearly 3D clouds with
        // georeferenced-like coordinates, and slightly non-planar ones, are still general
        for (final var shift : new double[]{1e5, 5e5, 1e6}) {
            final var thick = createPlanarityEstimator(shift, 10.0, 7.0, true);
            thick.computeWorldControlPointsAndPointConfiguration();
            assertFalse(thick.isPlanar());

            final var thin = createPlanarityEstimator(shift, 1.0, 1e-3, true);
            thin.computeWorldControlPointsAndPointConfiguration();
            assertFalse(thin.isPlanar());

            final var flat = createPlanarityEstimator(shift, 1.0, 0.0, true);
            flat.computeWorldControlPointsAndPointConfiguration();
            assertTrue(flat.isPlanar());
        }
    }

    @Test
    void estimate_whenPlanarConfigurationNotAllowed_isPlanarReturnsFalse() throws GeometryException,
            LockedException, NotReadyException {
        for (final var shift : new double[]{0.0, 1e3}) {
            final var estimator = createPlanarityEstimator(shift, 1.0, 0.0, false);
            assertFalse(estimator.isPlanarConfigurationAllowed());
            estimator.estimate();
            assertFalse(estimator.isPlanar());
        }
    }

    @Test
    void estimate_whenGeneralConfigurationAndSuggestedRotationEnabled_returnsEstimatedPinholeCamera() throws WrongListSizesException, LockedException,
            NotReadyException, CameraException, NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create rotation parameters
            final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new Quaternion(roll, pitch, yaw);
            rotation.normalize();

            // create camera center
            final var cameraCenterArray = new double[3];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // instantiate camera
            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);

            // normalize the camera to improve accuracy
            camera.normalize();

            final var nPoints = EPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                final var point3D = new InhomogeneousPoint3D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            // add error to projected points
            final var errorRandomizer = new GaussianRandomizer(0.0, ERROR_STD);

            for (final var point2D : points2D) {
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                point2D.setInhomogeneousCoordinates(point2D.getInhomX() + errorX,
                        point2D.getInhomY() + errorY);
            }

            assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D,
                    this);
            estimator.setSuggestRotationEnabled(true);
            estimator.setSuggestedRotationValue(rotation);

            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());

            reset();

            final PinholeCamera estimatedCamera;
            try {
                estimatedCamera = estimator.estimate();
            } catch (final PinholeCameraEstimatorException e) {
                continue;
            }

            assertFalse(estimator.isPlanar());
            assertFalse(estimator.isLocked());
            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertEquals(0, estimationProgressChange);

            assertNotNull(estimatedCamera);

            // decompose estimated camera and check its parameters
            // fix camera sign, which is arbitrary, so that the decomposed rotation is correct
            estimatedCamera.fixCameraSign();
            estimatedCamera.decompose();

            // comparing rotation
            final var estimatedQ = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedQ.normalize();

            // estimate without suggestion
            estimator.setSuggestRotationEnabled(false);

            final PinholeCamera estimatedCameraNoSuggestion;
            try {
                estimatedCameraNoSuggestion = estimator.estimate();
            } catch (final PinholeCameraEstimatorException e) {
                continue;
            }

            estimatedCameraNoSuggestion.fixCameraSign();
            estimatedCameraNoSuggestion.decompose();

            final var estimatedQNoSuggestion = estimatedCameraNoSuggestion.getCameraRotation().toQuaternion();

            // check that rotation has become closer to suggested value
            final var diffEstimatedNoSuggestion = Math.pow(rotation.getA() - estimatedQNoSuggestion.getA(), 2.0)
                    + Math.pow(rotation.getB() - estimatedQNoSuggestion.getB(), 2.0)
                    + Math.pow(rotation.getC() - estimatedQNoSuggestion.getC(), 2.0)
                    + Math.pow(rotation.getD() - estimatedQNoSuggestion.getD(), 2.0);
            final var diffEstimated = Math.pow(rotation.getA() - estimatedQ.getA(), 2.0)
                    + Math.pow(rotation.getB() - estimatedQ.getB(), 2.0)
                    + Math.pow(rotation.getC() - estimatedQ.getC(), 2.0)
                    + Math.pow(rotation.getD() - estimatedQ.getD(), 2.0);

            if (diffEstimatedNoSuggestion > diffEstimated) {
                numValid++;
            }

            if (numValid > 0) {
                break;
            }
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenGeneralConfigurationAndSuggestedCenterEnabled_returnsEstimatedPinholeCamera() throws WrongListSizesException, LockedException, NotReadyException,
            CameraException, NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create rotation parameters
            final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new Quaternion(roll, pitch, yaw);
            rotation.normalize();

            // create camera center
            final var cameraCenterArray = new double[3];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // instantiate camera
            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);

            // normalize the camera to improve accuracy
            camera.normalize();

            final var nPoints = EPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                final var point3D = new InhomogeneousPoint3D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            // add error to projected points
            final var errorRandomizer = new GaussianRandomizer(0.0, ERROR_STD);

            for (final var point2D : points2D) {
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                point2D.setInhomogeneousCoordinates(point2D.getInhomX() + errorX,
                        point2D.getInhomY() + errorY);
            }

            assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D,
                    this);
            estimator.setSuggestCenterEnabled(true);
            estimator.setSuggestedCenterValue(cameraCenter);

            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());

            reset();

            final PinholeCamera estimatedCamera;
            try {
                estimatedCamera = estimator.estimate();
            } catch (final PinholeCameraEstimatorException e) {
                continue;
            }

            assertFalse(estimator.isPlanar());
            assertFalse(estimator.isLocked());
            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertEquals(0, estimationProgressChange);

            assertNotNull(estimatedCamera);

            // decompose estimated camera and check its parameters
            estimatedCamera.decompose();

            // comparing center
            final var estimatedCenter = estimatedCamera.getCameraCenter();

            // estimate without suggestion
            estimator.setSuggestCenterEnabled(false);

            final PinholeCamera estimatedCameraNoSuggestion;
            try {
                estimatedCameraNoSuggestion = estimator.estimate();
            } catch (final PinholeCameraEstimatorException e) {
                continue;
            }

            estimatedCameraNoSuggestion.decompose();

            final var estimatedCenterNoSuggestion = estimatedCameraNoSuggestion.getCameraCenter();

            // check that camera center has become closer to suggested value
            if (cameraCenter.distanceTo(estimatedCenterNoSuggestion) >
                    cameraCenter.distanceTo(estimatedCenter)) {
                numValid++;
            }

            if (numValid > 0) {
                break;
            }
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenGeneralConfigurationAndZeroSkewnessZeroPrincipalPointAndEqualsFocalLengthAndNoSuggestion_returnsEstimatedPinholeCamera()
            throws WrongListSizesException, LockedException, NotReadyException, CameraException, NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create rotation parameters
            final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new Quaternion(roll, pitch, yaw);
            rotation.normalize();

            // create camera center
            final var cameraCenterArray = new double[3];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // instantiate camera
            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);

            // normalize the camera to improve accuracy
            camera.normalize();

            final var nPoints = EPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                final var point3D = new InhomogeneousPoint3D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D,
                    this);

            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());

            reset();

            final PinholeCamera estimatedCamera;
            try {
                estimatedCamera = estimator.estimate();
            } catch (final PinholeCameraEstimatorException e) {
                continue;
            }

            assertFalse(estimator.isPlanar());
            assertFalse(estimator.isLocked());
            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertEquals(0, estimationProgressChange);

            assertNotNull(estimatedCamera);

            // decompose estimated camera and check its parameters
            estimatedCamera.decompose();

            // Comparing camera intrinsic parameters
            final var estimatedIntrinsic = estimatedCamera.getIntrinsicParameters();

            assertEquals(focalLength, estimatedIntrinsic.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, estimatedIntrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(skewness, estimatedIntrinsic.getSkewness(), ABSOLUTE_ERROR);

            // comparing estimated camera center
            final var estimatedCameraCenter = estimatedCamera.getCameraCenter();
            if (!cameraCenter.equals(estimatedCameraCenter, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(cameraCenter.equals(estimatedCameraCenter, ABSOLUTE_ERROR));

            // comparing estimated rotation
            final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedRotation.normalize();

            final var rotMatrix = rotation.asInhomogeneousMatrix();
            final var estimatedRotMatrix = estimatedRotation.asInhomogeneousMatrix();

            assertEquals(rotation.getA(), estimatedRotation.getA(), ABSOLUTE_ERROR);
            assertEquals(rotation.getB(), estimatedRotation.getB(), ABSOLUTE_ERROR);
            assertEquals(rotation.getC(), estimatedRotation.getC(), ABSOLUTE_ERROR);
            assertEquals(rotation.getD(), estimatedRotation.getD(), ABSOLUTE_ERROR);

            assertTrue(rotMatrix.equals(estimatedRotMatrix, ABSOLUTE_ERROR));

            // project original points using estimated camera
            final var estimatedPoints2D = estimatedCamera.project(points3D);

            // check that points2D and estimated points2D are equal
            for (var i = 0; i < nPoints; i++) {
                final var point2D = points2D.get(i);
                final var estimatedPoint2D = estimatedPoints2D.get(i);

                assertTrue(point2D.equals(estimatedPoint2D, ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenPlanarConfigurationAndZeroSkewnessZeroPrincipalPointAndEqualsFocalLengthAndNoSuggestion_returnsEstimatedPinholeCamera()
            throws WrongListSizesException, LockedException, NotReadyException, CameraException, NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create rotation parameters
            final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new Quaternion(roll, pitch, yaw);
            rotation.normalize();

            // create camera center
            final var cameraCenterArray = new double[3];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // instantiate camera
            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);

            // normalize the camera to improve accuracy
            camera.normalize();

            // generate plane parallel to the camera's principal plane and
            // located at certain distance from it.
            final var principalAxis = camera.getPrincipalAxisArray();
            final var depth = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var centroid = new InhomogeneousPoint3D(
                    cameraCenter.getInhomX() + depth * principalAxis[0],
                    cameraCenter.getInhomY() + depth * principalAxis[1],
                    cameraCenter.getInhomZ() + depth * principalAxis[2]);
            assertTrue(camera.isPointInFrontOfCamera(centroid));

            final var plane = new Plane(centroid, principalAxis);

            final var nPoints = EPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var a = plane.getA();
            final var b = plane.getB();
            final var c = plane.getC();
            final var d = plane.getD();

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                // get a random point belonging to the plane
                // a*x + b*y + c*z + d*w = 0
                // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                final double homX;
                final double homY;
                final var homW = 1.0;
                final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                if (Math.abs(b) > ABSOLUTE_ERROR) {
                    homX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    homY = -(a * homX + c * homZ + d * homW) / b;
                } else {
                    homY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    homX = -(b * homY + c * homZ + d * homW) / a;
                }

                final var point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                assertTrue(plane.isLocus(point3D));
                assertTrue(camera.isPointInFrontOfCamera(point3D));

                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            assertTrue(EPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D,
                    this);

            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());

            reset();

            final PinholeCamera estimatedCamera;
            try {
                estimatedCamera = estimator.estimate();
            } catch (final PinholeCameraEstimatorException e) {
                continue;
            }

            assertTrue(estimator.isPlanar());
            assertFalse(estimator.isLocked());
            assertEquals(1, estimateStart);
            assertEquals(1, estimateEnd);
            assertEquals(0, estimationProgressChange);

            assertNotNull(estimatedCamera);

            // decompose estimated camera and check its parameters
            estimatedCamera.decompose();

            // Comparing camera intrinsic parameters
            final var estimatedIntrinsic = estimatedCamera.getIntrinsicParameters();

            assertEquals(focalLength, estimatedIntrinsic.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, estimatedIntrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(skewness, estimatedIntrinsic.getSkewness(), ABSOLUTE_ERROR);

            // comparing estimated camera center
            final var estimatedCameraCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
            if (!cameraCenter.equals(estimatedCameraCenter, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(cameraCenter.equals(estimatedCameraCenter, ABSOLUTE_ERROR));

            // comparing estimated rotation
            final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedRotation.normalize();

            final var rotMatrix = rotation.asInhomogeneousMatrix();
            final var estimatedRotMatrix = estimatedRotation.asInhomogeneousMatrix();

            assertEquals(rotation.getA(), estimatedRotation.getA(), ABSOLUTE_ERROR);
            assertEquals(rotation.getB(), estimatedRotation.getB(), ABSOLUTE_ERROR);
            assertEquals(rotation.getC(), estimatedRotation.getC(), ABSOLUTE_ERROR);
            assertEquals(rotation.getD(), estimatedRotation.getD(), ABSOLUTE_ERROR);

            assertTrue(rotMatrix.equals(estimatedRotMatrix, ABSOLUTE_ERROR));

            // project original points using estimated camera
            final var estimatedPoints2D = estimatedCamera.project(points3D);

            // check that points2D and estimated points2D are equal
            for (var i = 0; i < nPoints; i++) {
                final var point2D = points2D.get(i);
                final var estimatedPoint2D = estimatedPoints2D.get(i);

                assertTrue(point2D.equals(estimatedPoint2D, ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void decomposeCovariance_whenTightToleranceConverges_returnsTightTolerance() throws AlgebraException {
        final var decomposer = new SingularValueDecomposer(createCovariance());

        final var eps = AbstractPnPPinholeCameraEstimator.decomposeCovariance(decomposer);

        assertEquals(4.0 * Math.ulp(1.0), eps, 0.0);
        assertEquals(eps, decomposer.getEps(), 0.0);
        assertTrue(decomposer.isDecompositionAvailable());
    }

    @Test
    void decomposeCovariance_whenTightToleranceDoesNotConverge_retriesWithDefaultTolerance() throws AlgebraException {
        final var decomposer = new TightToleranceFailingDecomposer(createCovariance(), false);

        final var eps = AbstractPnPPinholeCameraEstimator.decomposeCovariance(decomposer);

        assertEquals(SingularValueDecomposer.EPS, eps, 0.0);
        assertEquals(SingularValueDecomposer.EPS, decomposer.getEps(), 0.0);
        assertEquals(2, decomposer.attempts);
        assertTrue(decomposer.isDecompositionAvailable());
    }

    @Test
    void decomposeCovariance_whenDefaultToleranceDoesNotConvergeEither_throwsNoConvergenceException()
            throws AlgebraException {
        final var decomposer = new TightToleranceFailingDecomposer(createCovariance(), true);

        assertThrows(NoConvergenceException.class,
                () -> AbstractPnPPinholeCameraEstimator.decomposeCovariance(decomposer));
        assertEquals(2, decomposer.attempts);
    }

    @Test
    void estimate_whenAllImagePointsCoincide_throwsPinholeCameraEstimatorExceptionAndIsNotLocked()
            throws GeometryException, LockedException, NotReadyException {
        final var randomizer = new UniformRandomizer(new Random(LOCK_SCENE_SEED));
        final var points3D = new ArrayList<Point3D>();
        final var points2D = new ArrayList<Point2D>();
        for (var i = 0; i < 8; i++) {
            points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(-5.0, 5.0),
                    randomizer.nextDouble(-5.0, 5.0), randomizer.nextDouble(8.0, 15.0)));
            points2D.add(new InhomogeneousPoint2D(10.0, 20.0));
        }
        final var intrinsic = new PinholeCameraIntrinsicParameters(120.0, 120.0, 95.0, 95.0, 0.0);

        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D);
        assertThrows(PinholeCameraEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());

        final var camera = new PinholeCamera(intrinsic, new Quaternion(), new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        estimator.setLists(points3D, camera.project(points3D));
        assertNotNull(estimator.estimate());
        assertFalse(estimator.isLocked());
    }

    private void reset() {
        estimateStart = estimateEnd = estimationProgressChange = 0;
    }

    private static void checkIsLocked(final EPnPPointCorrespondencePinholeCameraEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setLists(null, null));
        assertThrows(LockedException.class, () -> estimator.setPlanarConfigurationAllowed(true));
        assertThrows(LockedException.class, () -> estimator.setNullspaceDimension2Allowed(true));
        assertThrows(LockedException.class, () -> estimator.setNullspaceDimension3Allowed(true));
        assertThrows(LockedException.class, () -> estimator.setPlanarThreshold(1e9));
        assertThrows(LockedException.class, () -> estimator.setIntrinsic(null));
        assertThrows(LockedException.class, () -> estimator.setPointCorrespondencesNormalized(true));
        assertThrows(LockedException.class, estimator::estimate);
        assertThrows(LockedException.class, () -> estimator.setSuggestSkewnessValueEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setSuggestedSkewnessValue(0.0));
        assertThrows(LockedException.class, () -> estimator.setSuggestHorizontalFocalLengthEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setSuggestedHorizontalFocalLengthValue(0.0));
        assertThrows(LockedException.class, () -> estimator.setSuggestVerticalFocalLengthEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setSuggestedVerticalFocalLengthValue(0.0));
        assertThrows(LockedException.class, () -> estimator.setSuggestAspectRatioEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setSuggestedAspectRatioValue(1.0));
        assertThrows(LockedException.class, () -> estimator.setSuggestPrincipalPointEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setSuggestedPrincipalPointValue(null));
        assertThrows(LockedException.class, () -> estimator.setSuggestRotationEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setSuggestedRotationValue(null));
        assertThrows(LockedException.class, () -> estimator.setSuggestCenterEnabled(true));
        assertThrows(LockedException.class, () -> estimator.setSuggestedCenterValue(null));
        assertThrows(LockedException.class, () -> estimator.setMinSuggestionWeight(1.0));
        assertThrows(LockedException.class, () -> estimator.setMaxSuggestionWeight(1.0));
        assertThrows(LockedException.class, () -> estimator.setMinMaxSuggestionWeight(1.0, 1.0));
        assertThrows(LockedException.class, () -> estimator.setSuggestionWeightStep(0.2));
        assertTrue(estimator.isLocked());
    }

    private static double relativeOutOfPlaneVariance(final EPnPPointCorrespondencePinholeCameraEstimator estimator)
            throws AlgebraException, GeometryException {
        final var points = estimator.getPoints3D();
        final var centroid = Point3D.centroid(points);
        final var covariance = new com.irurueta.algebra.Matrix(3, 3);
        for (final var point : points) {
            final var d = new double[]{point.getInhomX() - centroid.getInhomX(),
                    point.getInhomY() - centroid.getInhomY(), point.getInhomZ() - centroid.getInhomZ()};
            for (var i = 0; i < 3; i++) {
                for (var j = 0; j < 3; j++) {
                    covariance.setElementAt(i, j, covariance.getElementAt(i, j) + d[i] * d[j] / points.size());
                }
            }
        }
        final var decomposer = new com.irurueta.algebra.SingularValueDecomposer(covariance);
        AbstractPnPPinholeCameraEstimator.decomposeCovariance(decomposer);
        final var singularValues = decomposer.getSingularValues();
        return singularValues[2] / singularValues[0];
    }

    private static EPnPPointCorrespondencePinholeCameraEstimator createPlanarityEstimator(
            final double shift, final double spread, final double outOfPlane, final boolean planarAllowed)
            throws LockedException, GeometryException {
        final var randomizer = new UniformRandomizer(new Random(PLANARITY_SEED));
        final var intrinsic = new PinholeCameraIntrinsicParameters(120.0, 120.0, 95.0, 95.0, 0.0);
        final var camera = new PinholeCamera(intrinsic, new Quaternion(), new InhomogeneousPoint3D(0.0, 0.0, 0.0));

        final var points3D = new ArrayList<Point3D>();
        for (var i = 0; i < PLANARITY_POINTS; i++) {
            final var x = shift + randomizer.nextDouble(-spread, spread);
            final var y = 0.7 * shift + randomizer.nextDouble(-spread, spread);
            // tilted plane in front of the camera, plus an optional out of plane offset
            final var z = 10.0 + shift + 0.3 * x + 0.2 * y
                    + (outOfPlane != 0.0 ? randomizer.nextDouble(-outOfPlane, outOfPlane) : 0.0);
            points3D.add(new InhomogeneousPoint3D(x, y, z));
        }
        final var points2D = camera.project(points3D);

        final var estimator = new EPnPPointCorrespondencePinholeCameraEstimator(intrinsic, points3D, points2D);
        estimator.setPlanarConfigurationAllowed(planarAllowed);
        return estimator;
    }

    private static Matrix createCovariance() throws AlgebraException {
        final var covariance = new Matrix(3, 3);
        covariance.setElementAt(0, 0, 4.0);
        covariance.setElementAt(1, 1, 2.0);
        covariance.setElementAt(2, 2, 1.0);
        covariance.setElementAt(0, 1, 0.5);
        covariance.setElementAt(1, 0, 0.5);
        return covariance;
    }

    private static void cross(final double[] a, final double[] b, final double[] result) {
        result[0] = a[1] * b[2] - a[2] * b[1];
        result[1] = a[2] * b[0] - a[0] * b[2];
        result[2] = a[0] * b[1] - a[1] * b[0];
        final var norm = Math.sqrt(result[0] * result[0] + result[1] * result[1] + result[2] * result[2]);
        result[0] /= norm;
        result[1] /= norm;
        result[2] /= norm;
    }

    /**
     * Decomposer that fails to converge whenever its tolerance is tighter than the default one (or always, when
     * configured so), to exercise the retry of {@link AbstractPnPPinholeCameraEstimator#decomposeCovariance}.
     */
    private static final class TightToleranceFailingDecomposer extends SingularValueDecomposer {

        private final boolean alwaysFail;

        private int attempts;

        private TightToleranceFailingDecomposer(final Matrix inputMatrix, final boolean alwaysFail) {
            super(inputMatrix);
            this.alwaysFail = alwaysFail;
        }

        @Override
        public void decompose() throws com.irurueta.algebra.NotReadyException, com.irurueta.algebra.LockedException,
                DecomposerException {
            attempts++;
            if (alwaysFail || getEps() < SingularValueDecomposer.EPS) {
                throw new NoConvergenceException();
            }
            super.decompose();
        }
    }
}
