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
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.*;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class UPnPPointCorrespondencePinholeCameraEstimatorTest implements PinholeCameraEstimatorListener {

    /**
     * Maximum time, in seconds, a randomized test is allowed to run before failing, so that a test that never ends
     * (e.g. a sampling loop that cannot be satisfied) fails instead of blocking the build.
     */
    private static final long TEST_TIMEOUT_SECONDS = 60;

    private static final double ABSOLUTE_ERROR = 1e-6;
    private static final double LARGE_ABSOLUTE_ERROR = 1e-3;
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 1e-1;
    private static final double ULTRA_LARGE_ABSOLUTE_ERROR = 1.0;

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

    private static final double PLANE_SLANT_DEGREES = 45.0;

    private static final long PLANAR_REGRESSION_SEED = 42L;
    private static final int PLANAR_REGRESSION_TIMES = 50;
    private static final int PLANAR_REGRESSION_POINTS = 20;
    private static final double PLANAR_REGRESSION_CENTER_ERROR = 1e-3;

    private static final long PLANARITY_SEED = 7L;

    private static final long LOCK_SCENE_SEED = 11L;
    private static final int PLANARITY_POINTS = 30;

    private static final long SKEWNESS_REGRESSION_SEED = 1234L;
    private static final int SKEWNESS_REGRESSION_SCENES = 10;
    private static final int MIN_SKEWNESS_REGRESSION_POINTS = 6;
    private static final int MAX_SKEWNESS_REGRESSION_POINTS = 100;
    /**
     * Skewness values relative to the focal length.
     */
    private static final double SKEWNESS_REGRESSION_RATIO = 0.04;
    private static final double PLANAR_SKEWNESS_REGRESSION_RATIO = 0.09;
    private static final double LARGE_SKEWNESS_REGRESSION_RATIO = 0.12;
    private static final double SKEWNESS_REGRESSION_ERROR = 1e-5;

    private int estimateStart;
    private int estimateEnd;
    private int estimationProgressChange;

    @Override
    public void onEstimateStart(final PinholeCameraEstimator estimator) {
        estimateStart++;
        checkIsLocked((UPnPPointCorrespondencePinholeCameraEstimator) estimator);
    }

    @Override
    public void onEstimateEnd(final PinholeCameraEstimator estimator) {
        estimateEnd++;
        checkIsLocked((UPnPPointCorrespondencePinholeCameraEstimator) estimator);
    }

    @Override
    public void onEstimationProgressChange(final PinholeCameraEstimator estimator, final float progress) {
        estimationProgressChange++;
        checkIsLocked((UPnPPointCorrespondencePinholeCameraEstimator) estimator);
    }

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(6, PointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES);
        assertTrue(PointCorrespondencePinholeCameraEstimator.DEFAULT_NORMALIZE_POINT_CORRESPONDENCES);
        assertEquals(1e-8, PointCorrespondencePinholeCameraEstimator.EPS, 0.0);
        assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED);
        assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION2_ALLOWED);
        assertEquals(1e13, UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD, 0.0);
        assertEquals(0.0, UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_SKEWNESS, 0.0);
        assertEquals(0.0, UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_HORIZONTAL_PRINCIPAL_POINT, 0.0);
        assertEquals(0.0, UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_VERTICAL_PRINCIPAL_POINT, 0.0);
    }

    @Test
    void constructor_whenValidAndInvalidArguments_initializesEstimatorOrThrows() throws WrongListSizesException, NotAvailableException {
        // testing constructor without parameters
        var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check correctness
        assertEquals(PinholeCameraEstimatorType.UPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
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
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_SKEWNESS, estimator.getSkewness(),
                0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_HORIZONTAL_PRINCIPAL_POINT,
                estimator.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_VERTICAL_PRINCIPAL_POINT,
                estimator.getVerticalPrincipalPoint(), 0.0);
        assertFalse(estimator.isPlanar());

        // testing constructor with listener
        estimator = new UPnPPointCorrespondencePinholeCameraEstimator(this);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.UPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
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
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_SKEWNESS, estimator.getSkewness(),
                0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_HORIZONTAL_PRINCIPAL_POINT,
                estimator.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_VERTICAL_PRINCIPAL_POINT,
                estimator.getVerticalPrincipalPoint(), 0.0);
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

        estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.UPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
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
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_SKEWNESS, estimator.getSkewness(),
                0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_HORIZONTAL_PRINCIPAL_POINT,
                estimator.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_VERTICAL_PRINCIPAL_POINT,
                estimator.getVerticalPrincipalPoint(), 0.0);
        assertFalse(estimator.isPlanar());

        // Force WrongListSizesException
        final var wrong3D = new ArrayList<Point3D>();
        final var wrong2D = new ArrayList<Point2D>();
        assertThrows(WrongListSizesException.class, () -> new UPnPPointCorrespondencePinholeCameraEstimator(wrong3D,
                points2D));
        assertThrows(WrongListSizesException.class, () -> new UPnPPointCorrespondencePinholeCameraEstimator(points3D,
                wrong2D));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new UPnPPointCorrespondencePinholeCameraEstimator(
                null, points2D));
        assertThrows(IllegalArgumentException.class, () -> new UPnPPointCorrespondencePinholeCameraEstimator(
                points3D, null));

        // testing constructor with lists and listener
        estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);

        // check correctness
        assertEquals(PinholeCameraEstimatorType.UPNP_PINHOLE_CAMERA_ESTIMATOR, estimator.getType());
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
        assertEquals(EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_SKEWNESS, estimator.getSkewness(),
                0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_HORIZONTAL_PRINCIPAL_POINT,
                estimator.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_VERTICAL_PRINCIPAL_POINT,
                estimator.getVerticalPrincipalPoint(), 0.0);
        assertFalse(estimator.isPlanar());

        // Force WrongListSizesException
        assertThrows(WrongListSizesException.class, () -> new UPnPPointCorrespondencePinholeCameraEstimator(wrong3D,
                points2D, this));
        assertThrows(WrongListSizesException.class, () -> new UPnPPointCorrespondencePinholeCameraEstimator(points3D,
                wrong2D, this));

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new UPnPPointCorrespondencePinholeCameraEstimator(
                null, points2D, this));
        assertThrows(IllegalArgumentException.class, () -> new UPnPPointCorrespondencePinholeCameraEstimator(points3D,
                null, this));
    }

    @Test
    void setPointCorrespondencesNormalized_whenToggled_arePointCorrespondencesNormalizedReturnsSameValue() throws LockedException {

        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        assertFalse(estimator.arePointCorrespondencesNormalized());

        // check it can't be enabled
        estimator.setPointCorrespondencesNormalized(true);

        assertFalse(estimator.arePointCorrespondencesNormalized());
    }

    @Test
    void setLists_whenValidAndInvalid_updatesListsAndReadinessOrThrows() throws LockedException, IllegalArgumentException,
            WrongListSizesException, NotAvailableException {

        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check that lists are not available
        assertFalse(estimator.areListsAvailable());
        assertFalse(estimator.isReady());
        assertThrows(NotAvailableException.class, estimator::getPoints2D);
        assertThrows(NotAvailableException.class, estimator::getPoints3D);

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
        assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

        estimator.setLists(points3D, points2D);

        // check correctness
        assertEquals(points3D, estimator.getPoints3D());
        assertEquals(points2D, estimator.getPoints2D());
        assertTrue(estimator.areListsAvailable());
        assertTrue(estimator.isReady());

        // Force WrongListSizesException
        final var wrong3D = new ArrayList<Point3D>();
        final var wrong2D = new ArrayList<Point2D>();
        assertFalse(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(wrong3D, points2D));
        assertThrows(WrongListSizesException.class, () -> estimator.setLists(wrong3D, points2D));
        assertFalse(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, wrong2D));
        assertThrows(WrongListSizesException.class, () -> estimator.setLists(points3D, wrong2D));

        // Force IllegalArgumentException
        assertFalse(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(null, points2D));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLists(null, points2D));
        assertFalse(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, null));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLists(points3D, null));
    }

    @Test
    void setListener_whenSet_getListenerReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        assertNull(estimator.getListener());

        // set listener
        estimator.setListener(this);

        // check correctness
        assertSame(this, estimator.getListener());
    }

    @Test
    void setSuggestSkewnessValueEnabled_whenToggled_isSuggestSkewnessValueEnabledReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(0.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);

        // set new value
        estimator.setSuggestedHorizontalFocalLengthValue(100.0);

        // check correctness
        assertEquals(100.0, estimator.getSuggestedHorizontalFocalLengthValue(), 0.0);
    }

    @Test
    void setSuggestVerticalFocalLengthEnabled_whenToggled_isSuggestVerticalFocalLengthEnabledReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(0.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);

        // set new value
        estimator.setSuggestedVerticalFocalLengthValue(100.0);

        // check correctness
        assertEquals(100.0, estimator.getSuggestedVerticalFocalLengthValue(), 0.0);
    }

    @Test
    void setSuggestAspectRatioEnabled_whenToggled_isSuggestAspectRatioEnabledReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());

        // set new value
        estimator.setSuggestRotationEnabled(!PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_ROTATION_ENABLED, estimator.isSuggestRotationEnabled());
    }

    @Test
    void setSuggestedRotationValue_whenValid_getSuggestedRotationValueReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());

        // set new value
        estimator.setSuggestCenterEnabled(!PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED);

        // check correctness
        assertEquals(!PinholeCameraEstimator.DEFAULT_SUGGEST_CENTER_ENABLED, estimator.isSuggestCenterEnabled());
    }

    @Test
    void setSuggestedCenterValue_whenValid_getSuggestedCenterValueReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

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
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED,
                estimator.isPlanarConfigurationAllowed());

        // set new value
        estimator.setPlanarConfigurationAllowed(
                !UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED);

        // check correctness
        assertEquals(!UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED,
                estimator.isPlanarConfigurationAllowed());
    }

    @Test
    void setNullspaceDimension2Allowed_whenToggled_isNullspaceDimension2AllowedReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check default value
        assertTrue(estimator.isNullspaceDimension2Allowed());

        // set new value
        estimator.setNullspaceDimension2Allowed(false);

        // check correctness
        assertFalse(estimator.isNullspaceDimension2Allowed());
    }

    @Test
    void setPlanarThreshold_whenValid_getPlanarThresholdReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check correctness
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD,
                estimator.getPlanarThreshold(), 0.0);

        // set new value
        estimator.setPlanarThreshold(1e-3);

        // check correctness
        assertEquals(1e-3, estimator.getPlanarThreshold(), 0.0);
    }

    @Test
    void setSkewness_whenValid_getSkewnessReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check correctness
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_SKEWNESS, estimator.getSkewness(),
                0.0);

        // set new value
        estimator.setSkewness(1e-3);

        // check correctness
        assertEquals(1e-3, estimator.getSkewness(), 0.0);
    }

    @Test
    void setHorizontalPrincipalPoint_whenValid_getHorizontalPrincipalPointReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check correctness
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_HORIZONTAL_PRINCIPAL_POINT,
                estimator.getHorizontalPrincipalPoint(), 0.0);

        // set new value
        estimator.setHorizontalPrincipalPoint(100.0);

        // check correctness
        assertEquals(100.0, estimator.getHorizontalPrincipalPoint(), 0.0);
    }

    @Test
    void setVerticalPrincipalPoint_whenValid_getVerticalPrincipalPointReturnsSameValue() throws LockedException {
        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator();

        // check correctness
        assertEquals(UPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_VERTICAL_PRINCIPAL_POINT,
                estimator.getVerticalPrincipalPoint(), 0.0);

        // set new value
        estimator.setVerticalPrincipalPoint(100.0);

        // check correctness
        assertEquals(100.0, estimator.getVerticalPrincipalPoint(), 0.0);
    }

    @Test
    void estimate_whenGeneralConfigurationAndNoSuggestion_returnsEstimatedPinholeCamera() throws WrongListSizesException, LockedException, NotReadyException,
            CameraException, NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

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

            final var nPoints = UPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                final var point3D = new InhomogeneousPoint3D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);
            estimator.setSkewness(skewness);
            estimator.setHorizontalPrincipalPoint(horizontalPrincipalPoint);
            estimator.setVerticalPrincipalPoint(verticalPrincipalPoint);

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

            if (Math.abs(focalLength - estimatedIntrinsic.getHorizontalFocalLength()) > VERY_LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(focalLength, estimatedIntrinsic.getHorizontalFocalLength(), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(focalLength, estimatedIntrinsic.getVerticalFocalLength(), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(skewness, estimatedIntrinsic.getSkewness(), ABSOLUTE_ERROR);

            // comparing estimated camera center
            final var estimatedCameraCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
            if (!cameraCenter.equals(estimatedCameraCenter, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(cameraCenter.equals(estimatedCameraCenter, VERY_LARGE_ABSOLUTE_ERROR));

            // comparing estimated rotation
            final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedRotation.normalize();

            final var rotMatrix = rotation.asInhomogeneousMatrix();
            final var estimatedRotMatrix = estimatedRotation.asInhomogeneousMatrix();

            if (Math.abs(rotation.getA() - estimatedRotation.getA()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(rotation.getA(), estimatedRotation.getA(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(rotation.getB() - estimatedRotation.getB()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(rotation.getB(), estimatedRotation.getB(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(rotation.getC() - estimatedRotation.getC()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(rotation.getC(), estimatedRotation.getC(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(rotation.getD() - estimatedRotation.getD()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(rotation.getD(), estimatedRotation.getD(), LARGE_ABSOLUTE_ERROR);

            if (!rotMatrix.equals(estimatedRotMatrix, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(rotMatrix.equals(estimatedRotMatrix, LARGE_ABSOLUTE_ERROR));

            // project original points using estimated camera
            final var estimatedPoints2D = estimatedCamera.project(points3D);

            // check that points2D and estimated points2D are equal
            for (var i = 0; i < nPoints; i++) {
                final var point2D = points2D.get(i);
                final var estimatedPoint2D = estimatedPoints2D.get(i);

                assertTrue(point2D.equals(estimatedPoint2D, VERY_LARGE_ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenPlanarConfigurationAndNoSuggestion_returnsEstimatedPinholeCamera() throws WrongListSizesException, LockedException, NotReadyException,
            CameraException, NotAvailableException, AlgebraException {
        var numValid = 0;
        for (var t = 0; t < 5 * TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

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

            // plane is completely parallel to image plane
            var plane = new Plane(centroid, principalAxis);

            // we rotate plane slightly using a perpendicular axis
            var axis = camera.getHorizontalAxisPlane().getDirectorVector();
            final var angle = com.irurueta.geometry.Utils.convertToRadians(PLANE_SLANT_DEGREES);
            var planeRotation = new AxisRotation3D(axis, angle);
            plane = planeRotation.rotate(plane);

            axis = camera.getVerticalAxisPlane().getDirectorVector();
            planeRotation = new AxisRotation3D(axis, angle);
            plane = planeRotation.rotate(plane);

            // rotations are made around axes crossing the origin of coordinates, hence the rotated plane no longer
            // contains the centroid (which is in front of the camera): keep its orientation but make it cross the
            // centroid again
            plane = new Plane(centroid, plane.getDirectorVector());

            final var nPoints = UPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                // get a random point belonging to the plane and located in front of the true camera (otherwise the
                // expected solution would be the mirrored camera). Points are generated close enough to the
                // centroid, which is in front of the camera, so that no scene needs to be discarded
                final var point3D = randomPointInPlane(randomizer, plane, centroid, depth / 4.0);

                assertTrue(plane.isLocus(point3D));
                assertTrue(camera.isPointInFrontOfCamera(point3D));

                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);
            estimator.setSkewness(skewness);
            estimator.setHorizontalPrincipalPoint(horizontalPrincipalPoint);
            estimator.setVerticalPrincipalPoint(verticalPrincipalPoint);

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

            if (Math.abs(focalLength - estimatedIntrinsic.getHorizontalFocalLength()) > ULTRA_LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(focalLength, estimatedIntrinsic.getHorizontalFocalLength(), ULTRA_LARGE_ABSOLUTE_ERROR);
            assertEquals(focalLength, estimatedIntrinsic.getVerticalFocalLength(), ULTRA_LARGE_ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(skewness, estimatedIntrinsic.getSkewness(), ABSOLUTE_ERROR);

            // comparing estimated camera center
            final var estimatedCameraCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
            if (!cameraCenter.equals(estimatedCameraCenter, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(cameraCenter.equals(estimatedCameraCenter, VERY_LARGE_ABSOLUTE_ERROR));

            // comparing estimated rotation
            final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedRotation.normalize();

            final var rotMatrix = rotation.asInhomogeneousMatrix();
            final var estimatedRotMatrix = estimatedRotation.asInhomogeneousMatrix();

            if (Math.abs(rotation.getA() - estimatedRotation.getA()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(rotation.getA(), estimatedRotation.getA(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(rotation.getB() - estimatedRotation.getB()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(rotation.getB(), estimatedRotation.getB(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(rotation.getC() - estimatedRotation.getC()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(rotation.getC(), estimatedRotation.getC(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(rotation.getD() - estimatedRotation.getD()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(rotation.getD(), estimatedRotation.getD(), LARGE_ABSOLUTE_ERROR);

            assertTrue(rotMatrix.equals(estimatedRotMatrix, LARGE_ABSOLUTE_ERROR));

            // project original points using estimated camera
            final var estimatedPoints2D = estimatedCamera.project(points3D);

            // check that points2D and estimated points2D are equal
            for (var i = 0; i < nPoints; i++) {
                final var point2D = points2D.get(i);
                final var estimatedPoint2D = estimatedPoints2D.get(i);

                assertTrue(point2D.equals(estimatedPoint2D, VERY_LARGE_ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenGeneralConfigurationAndSuggestedRotationEnabled_returnsEstimatedPinholeCamera() throws WrongListSizesException, LockedException,
            NotReadyException, CameraException, NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // intrinsic parameters
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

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

            final var nPoints = UPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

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
                point2D.setInhomogeneousCoordinates(
                        point2D.getInhomX() + errorX,
                        point2D.getInhomY() + errorY);
            }

            assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);
            estimator.setSkewness(skewness);
            estimator.setHorizontalPrincipalPoint(horizontalPrincipalPoint);
            estimator.setVerticalPrincipalPoint(verticalPrincipalPoint);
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
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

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

            final var nPoints = UPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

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
                point2D.setInhomogeneousCoordinates(
                        point2D.getInhomX() + errorX,
                        point2D.getInhomY() + errorY);
            }

            assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);
            estimator.setSkewness(skewness);
            estimator.setHorizontalPrincipalPoint(horizontalPrincipalPoint);
            estimator.setVerticalPrincipalPoint(verticalPrincipalPoint);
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
            if (cameraCenter.distanceTo(estimatedCenterNoSuggestion) > cameraCenter.distanceTo(estimatedCenter)) {
                numValid++;
            }

            if (numValid > 0) {
                break;
            }
        }

        assertTrue(numValid > 0);
    }

    @Test
    void estimate_whenGeneralConfigurationAndZeroSkewnessZeroPrincipalPointAndNoSuggestion_returnsEstimatedPinholeCamera() throws WrongListSizesException,
            LockedException, NotReadyException, CameraException, NotAvailableException {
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

            final var nPoints = UPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                final var point3D = new InhomogeneousPoint3D(
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);
            estimator.setSkewness(skewness);
            estimator.setHorizontalPrincipalPoint(horizontalPrincipalPoint);
            estimator.setVerticalPrincipalPoint(verticalPrincipalPoint);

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

            assertEquals(focalLength, estimatedIntrinsic.getHorizontalFocalLength(), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(focalLength, estimatedIntrinsic.getVerticalFocalLength(), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(skewness, estimatedIntrinsic.getSkewness(), ABSOLUTE_ERROR);

            // comparing estimated camera center
            final var estimatedCameraCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
            if (!cameraCenter.equals(estimatedCameraCenter, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(cameraCenter.equals(estimatedCameraCenter, VERY_LARGE_ABSOLUTE_ERROR));

            // comparing estimated rotation
            final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedRotation.normalize();

            final var rotMatrix = rotation.asInhomogeneousMatrix();
            final var estimatedRotMatrix = estimatedRotation.asInhomogeneousMatrix();

            assertEquals(rotation.getA(), estimatedRotation.getA(), LARGE_ABSOLUTE_ERROR);
            assertEquals(rotation.getB(), estimatedRotation.getB(), LARGE_ABSOLUTE_ERROR);
            assertEquals(rotation.getC(), estimatedRotation.getC(), LARGE_ABSOLUTE_ERROR);
            assertEquals(rotation.getD(), estimatedRotation.getD(), LARGE_ABSOLUTE_ERROR);

            assertTrue(rotMatrix.equals(estimatedRotMatrix, LARGE_ABSOLUTE_ERROR));

            // project original points using estimated camera
            final var estimatedPoints2D = estimatedCamera.project(points3D);

            // check that points2D and estimated points2D are equal
            for (var i = 0; i < nPoints; i++) {
                final var point2D = points2D.get(i);
                final var estimatedPoint2D = estimatedPoints2D.get(i);

                assertTrue(point2D.equals(estimatedPoint2D, VERY_LARGE_ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenPlanarConfigurationAndZeroSkewnessZeroPrincipalPointAndNoSuggestion_returnsEstimatedPinholeCamera() throws WrongListSizesException, LockedException,
            NotReadyException, CameraException, NotAvailableException, AlgebraException {
        var numValid = 0;
        for (var t = 0; t < 5 * TIMES; t++) {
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

            // plane is completely parallel to image plane
            var plane = new Plane(centroid, principalAxis);

            // we rotate plane slightly using a perpendicular axis
            var axis = camera.getHorizontalAxisPlane().getDirectorVector();
            final var angle = com.irurueta.geometry.Utils.convertToRadians(PLANE_SLANT_DEGREES);
            var planeRotation = new AxisRotation3D(axis, angle);
            plane = planeRotation.rotate(plane);

            axis = camera.getVerticalAxisPlane().getDirectorVector();
            planeRotation = new AxisRotation3D(axis, angle);
            plane = planeRotation.rotate(plane);

            // rotations are made around axes crossing the origin of coordinates, hence the rotated plane no longer
            // contains the centroid (which is in front of the camera): keep its orientation but make it cross the
            // centroid again
            plane = new Plane(centroid, plane.getDirectorVector());

            final var nPoints = UPnPPointCorrespondencePinholeCameraEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;

            final var points3D = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                // get a random point belonging to the plane and located in front of the true camera (otherwise the
                // expected solution would be the mirrored camera). Points are generated close enough to the
                // centroid, which is in front of the camera, so that no scene needs to be discarded
                final var point3D = randomPointInPlane(randomizer, plane, centroid, depth / 4.0);

                assertTrue(plane.isLocus(point3D));
                assertTrue(camera.isPointInFrontOfCamera(point3D));

                points3D.add(point3D);
            }

            final var points2D = camera.project(points3D);

            assertTrue(UPnPPointCorrespondencePinholeCameraEstimator.areValidLists(points3D, points2D));

            final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);
            estimator.setSkewness(skewness);
            estimator.setHorizontalPrincipalPoint(horizontalPrincipalPoint);
            estimator.setVerticalPrincipalPoint(verticalPrincipalPoint);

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

            if (Math.abs(focalLength - estimatedIntrinsic.getHorizontalFocalLength()) > ULTRA_LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(focalLength, estimatedIntrinsic.getHorizontalFocalLength(), ULTRA_LARGE_ABSOLUTE_ERROR);
            assertEquals(focalLength, estimatedIntrinsic.getVerticalFocalLength(), ULTRA_LARGE_ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(skewness, estimatedIntrinsic.getSkewness(), ABSOLUTE_ERROR);

            // comparing estimated camera center
            final var estimatedCameraCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
            if (!cameraCenter.equals(estimatedCameraCenter, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(cameraCenter.equals(estimatedCameraCenter, VERY_LARGE_ABSOLUTE_ERROR));

            // comparing estimated rotation
            final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
            estimatedRotation.normalize();

            final var rotMatrix = rotation.asInhomogeneousMatrix();
            final var estimatedRotMatrix = estimatedRotation.asInhomogeneousMatrix();

            assertEquals(rotation.getA(), estimatedRotation.getA(), LARGE_ABSOLUTE_ERROR);
            assertEquals(rotation.getB(), estimatedRotation.getB(), LARGE_ABSOLUTE_ERROR);
            assertEquals(rotation.getC(), estimatedRotation.getC(), LARGE_ABSOLUTE_ERROR);
            assertEquals(rotation.getD(), estimatedRotation.getD(), LARGE_ABSOLUTE_ERROR);

            assertTrue(rotMatrix.equals(estimatedRotMatrix, LARGE_ABSOLUTE_ERROR));

            // project original points using estimated camera
            final var estimatedPoints2D = estimatedCamera.project(points3D);

            // check that points2D and estimated points2D are equal
            for (var i = 0; i < nPoints; i++) {
                final var point2D = points2D.get(i);
                final var estimatedPoint2D = estimatedPoints2D.get(i);

                assertTrue(point2D.equals(estimatedPoint2D, VERY_LARGE_ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Regression test: for planar configurations a camera seeing the plane from behind produces the same
     * projections as its reflection across the plane, so the estimator must return the pose that has the points in
     * front of the camera. The test counts the scenes for which the estimated camera center is the mirror image of
     * the true one across the plane, and the scenes that fail any other check.
     * <p>
     * Measurement before any fix (seed 42, 50 scenes, 20 points, plane slanted 45 degrees): 14 scenes return the
     * mirrored camera (center reflected across the plane, points behind the camera), 20 further scenes return a
     * camera that is neither the true one nor the mirrored one, and only 16 scenes return the true camera.
     *
     * @throws GeometryException if a camera operation fails (never happens).
     * @throws LockedException   never happens.
     * @throws NotReadyException never happens.
     * @throws AlgebraException  never happens.
     */
    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenPlanarPoints_returnsSolutionInFrontOfCamera() throws GeometryException, LockedException,
            NotReadyException, AlgebraException {
        final var randomizer = new UniformRandomizer(new Random(PLANAR_REGRESSION_SEED));
        var numPlanar = 0;
        var numMirrored = 0;
        var numFailed = 0;
        for (var t = 0; t < PLANAR_REGRESSION_TIMES; t++) {
            // UPnP estimates a single focal length, with zero skewness and principal point at the origin
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, 0.0, 0.0, 0.0);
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

            // points on a plane in front of the camera, slanted with respect to its principal plane (a fronto-parallel
            // plane does not allow estimating the focal length)
            final var principalAxis = camera.getPrincipalAxisArray();
            final var depth = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var helper = Math.abs(principalAxis[0]) < 0.9 ? new double[]{1.0, 0.0, 0.0}
                    : new double[]{0.0, 1.0, 0.0};
            final var perpendicular = new double[3];
            Utils.crossProduct(principalAxis, helper, perpendicular);
            ArrayUtils.normalize(perpendicular);
            final var slant = Math.toRadians(PLANE_SLANT_DEGREES);
            final var normal = new double[3];
            for (var i = 0; i < 3; i++) {
                normal[i] = Math.cos(slant) * principalAxis[i] + Math.sin(slant) * perpendicular[i];
            }
            final var centroid = new double[]{
                    cameraCenter.getInhomX() + depth * principalAxis[0],
                    cameraCenter.getInhomY() + depth * principalAxis[1],
                    cameraCenter.getInhomZ() + depth * principalAxis[2]};
            // two directions spanning the plane
            final var u = new double[3];
            final var v = new double[3];
            Utils.crossProduct(normal, helper, u);
            ArrayUtils.normalize(u);
            Utils.crossProduct(normal, u, v);
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < PLANAR_REGRESSION_POINTS; i++) {
                final var su = randomizer.nextDouble(-depth / 2.0, depth / 2.0);
                final var sv = randomizer.nextDouble(-depth / 2.0, depth / 2.0);
                final var point = new InhomogeneousPoint3D(
                        centroid[0] + su * u[0] + sv * v[0],
                        centroid[1] + su * u[1] + sv * v[1],
                        centroid[2] + su * u[2] + sv * v[2]);
                assertTrue(camera.isPointInFrontOfCamera(point));
                points3D.add(point);
            }
            final var points2D = camera.project(points3D);

            final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D);
            final var estimatedCamera = estimator.estimate();
            if (estimator.isPlanar()) {
                numPlanar++;
            }

            // the mirror image of the center across the plane is 2 * distance away along the plane normal
            final var estimatedCameraCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
            final var distance = (centroid[0] - cameraCenter.getInhomX()) * normal[0]
                    + (centroid[1] - cameraCenter.getInhomY()) * normal[1]
                    + (centroid[2] - cameraCenter.getInhomZ()) * normal[2];
            final var mirroredCameraCenter = new InhomogeneousPoint3D(
                    cameraCenter.getInhomX() + 2.0 * distance * normal[0],
                    cameraCenter.getInhomY() + 2.0 * distance * normal[1],
                    cameraCenter.getInhomZ() + 2.0 * distance * normal[2]);
            final var centerError = cameraCenter.distanceTo(estimatedCameraCenter);
            if (mirroredCameraCenter.distanceTo(estimatedCameraCenter) <= PLANAR_REGRESSION_CENTER_ERROR) {
                numMirrored++;
            }

            var inFront = true;
            for (final var point : points3D) {
                inFront &= estimatedCamera.isPointInFrontOfCamera(point);
            }
            if (!(centerError <= PLANAR_REGRESSION_CENTER_ERROR) || !inFront) {
                numFailed++;
            }
        }

        // all scenes are exactly planar and must be detected as such
        assertEquals(PLANAR_REGRESSION_TIMES, numPlanar);
        assertEquals(0, numMirrored, "mirrored cameras: " + numMirrored + " of " + PLANAR_REGRESSION_TIMES);
        assertEquals(0, numFailed, "failed scenes: " + numFailed + " of " + PLANAR_REGRESSION_TIMES);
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
            LockedException, AlgebraException {
        for (final var shift : new double[]{0.0, 1e3}) {
            final var estimator = createPlanarityEstimator(shift, 1.0, 0.0, false);
            assertFalse(estimator.isPlanarConfigurationAllowed());
            // forcing the general configuration on planar points is a degenerate case for which
            // estimation may fail, so the configuration step is checked directly
            estimator.computeWorldControlPointsAndPointConfiguration();
            assertFalse(estimator.isPlanar());
        }
    }

    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenSkewnessIsNotZeroAndPointsAreExact_returnsAccurateEstimate() throws GeometryException,
            LockedException, NotReadyException {
        checkSkewnessScenes(SKEWNESS_REGRESSION_RATIO, MAX_SKEWNESS_REGRESSION_POINTS, false);
    }

    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenSkewnessIsNotZeroAndSixExactPoints_returnsAccurateEstimate() throws GeometryException,
            LockedException, NotReadyException {
        checkSkewnessScenes(SKEWNESS_REGRESSION_RATIO, MIN_SKEWNESS_REGRESSION_POINTS, false);
    }

    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenSkewnessIsNegativeAndPointsAreExact_returnsAccurateEstimate() throws GeometryException,
            LockedException, NotReadyException {
        checkSkewnessScenes(-SKEWNESS_REGRESSION_RATIO, MAX_SKEWNESS_REGRESSION_POINTS, false);
    }

    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenSkewnessIsLargeAndPointsAreExact_returnsAccurateEstimate() throws GeometryException,
            LockedException, NotReadyException {
        checkSkewnessScenes(LARGE_SKEWNESS_REGRESSION_RATIO, MAX_SKEWNESS_REGRESSION_POINTS, false);
        checkSkewnessScenes(-LARGE_SKEWNESS_REGRESSION_RATIO, MAX_SKEWNESS_REGRESSION_POINTS, false);
    }

    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenSkewnessIsNotZeroAndPointsArePlanarAndExact_returnsAccurateEstimate() throws GeometryException,
            LockedException, NotReadyException {
        checkSkewnessScenes(PLANAR_SKEWNESS_REGRESSION_RATIO, MAX_SKEWNESS_REGRESSION_POINTS, true);
        checkSkewnessScenes(-PLANAR_SKEWNESS_REGRESSION_RATIO, MAX_SKEWNESS_REGRESSION_POINTS, true);
    }

    @Test
    @Timeout(TEST_TIMEOUT_SECONDS)
    void estimate_whenAllImagePointsCoincide_throwsPinholeCameraEstimatorExceptionAndIsNotLocked()
            throws GeometryException, LockedException, NotReadyException {
        final var points3D = lockScenePoints3D();
        final var points2D = new ArrayList<Point2D>();
        for (var i = 0; i < points3D.size(); i++) {
            points2D.add(new InhomogeneousPoint2D(10.0, 20.0));
        }

        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);
        assertThrows(PinholeCameraEstimatorException.class, estimator::estimate);
        assertFalse(estimator.isLocked());

        checkSucceedsAfterFailure(estimator, points3D);
    }

    private void checkSkewnessScenes(final double ratio, final int maxPoints, final boolean planar)
            throws GeometryException, LockedException, NotReadyException {
        for (var scene = 0; scene < SKEWNESS_REGRESSION_SCENES; scene++) {
            final var random = new Random(SKEWNESS_REGRESSION_SEED + scene);
            final var nPoints = MIN_SKEWNESS_REGRESSION_POINTS
                    + random.nextInt(maxPoints - MIN_SKEWNESS_REGRESSION_POINTS + 1);
            checkSkewnessScene(random, nPoints, ratio, planar);
        }
    }

    private void checkSkewnessScene(final Random random, final int nPoints, final double ratio, final boolean planar)
            throws GeometryException, LockedException, NotReadyException {
        final var randomizer = new UniformRandomizer(random);

        final var focalLength = randomizer.nextDouble(110.0, 130.0);
        final var skewness = ratio * focalLength;
        final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var rotation = new Quaternion(roll, pitch, yaw);
        rotation.normalize();

        final var cameraCenterArray = new double[3];
        randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

        final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
        camera.normalize();

        final var points3D = new ArrayList<Point3D>(nPoints);
        // points are created in camera coordinates, so that all of them are in front of the camera
        final var inverseRotation = rotation.inverseRotationAndReturnNew();
        for (var i = 0; i < nPoints; i++) {
            final var x = randomizer.nextDouble(-5.0, 5.0);
            final var y = randomizer.nextDouble(-5.0, 5.0);
            final var z = planar ? 12.0 + 0.8 * x + 0.3 * y : randomizer.nextDouble(8.0, 16.0);
            final var point = new InhomogeneousPoint3D(inverseRotation.rotate(new InhomogeneousPoint3D(x, y, z)));
            points3D.add(new InhomogeneousPoint3D(point.getInhomX() + cameraCenter.getInhomX(),
                    point.getInhomY() + cameraCenter.getInhomY(), point.getInhomZ() + cameraCenter.getInhomZ()));
        }
        final var points2D = camera.project(points3D);

        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D, this);
        estimator.setSkewness(skewness);
        estimator.setHorizontalPrincipalPoint(horizontalPrincipalPoint);
        estimator.setVerticalPrincipalPoint(verticalPrincipalPoint);

        reset();
        final var estimatedCamera = estimator.estimate();

        assertEquals(planar, estimator.isPlanar());
        assertFalse(estimator.isLocked());
        assertEquals(1, estimateStart);
        assertEquals(1, estimateEnd);
        assertEquals(0, estimationProgressChange);

        estimatedCamera.decompose();
        final var estimatedIntrinsic = estimatedCamera.getIntrinsicParameters();

        assertEquals(focalLength, estimatedIntrinsic.getHorizontalFocalLength(), SKEWNESS_REGRESSION_ERROR);
        assertEquals(focalLength, estimatedIntrinsic.getVerticalFocalLength(), SKEWNESS_REGRESSION_ERROR);
        assertEquals(skewness, estimatedIntrinsic.getSkewness(), SKEWNESS_REGRESSION_ERROR);
        assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(),
                SKEWNESS_REGRESSION_ERROR);
        assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(),
                SKEWNESS_REGRESSION_ERROR);

        final var estimatedCenter = new InhomogeneousPoint3D(estimatedCamera.getCameraCenter());
        assertTrue(cameraCenter.equals(estimatedCenter, SKEWNESS_REGRESSION_ERROR));

        final var estimatedRotation = estimatedCamera.getCameraRotation().toQuaternion();
        estimatedRotation.normalize();
        assertTrue(rotation.asInhomogeneousMatrix().equals(estimatedRotation.asInhomogeneousMatrix(),
                SKEWNESS_REGRESSION_ERROR));

        final var estimatedPoints2D = estimatedCamera.project(points3D);
        for (var i = 0; i < nPoints; i++) {
            assertTrue(points2D.get(i).equals(estimatedPoints2D.get(i), SKEWNESS_REGRESSION_ERROR));
        }
    }

    private void checkSucceedsAfterFailure(final UPnPPointCorrespondencePinholeCameraEstimator estimator,
                                           final List<Point3D> points3D)
            throws GeometryException, LockedException, NotReadyException {
        final var intrinsic = new PinholeCameraIntrinsicParameters(120.0, 120.0, 95.0, 95.0, 0.0);
        final var camera = new PinholeCamera(intrinsic, new Quaternion(), new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        final var validPoints2D = camera.project(points3D);

        estimator.setLists(points3D, validPoints2D);
        estimator.setHorizontalPrincipalPoint(95.0);
        estimator.setVerticalPrincipalPoint(95.0);
        assertNotNull(estimator.estimate());
        assertFalse(estimator.isLocked());
    }

    private static List<Point3D> lockScenePoints3D() {
        final var randomizer = new UniformRandomizer(new Random(LOCK_SCENE_SEED));
        final var points3D = new ArrayList<Point3D>();
        for (var i = 0; i < 8; i++) {
            points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(-5.0, 5.0),
                    randomizer.nextDouble(-5.0, 5.0), randomizer.nextDouble(8.0, 15.0)));
        }
        return points3D;
    }

    private void reset() {
        estimateStart = estimateEnd = estimationProgressChange = 0;
    }

    /**
     * Draws a random point belonging to provided plane, close enough to provided centroid to be located in front of
     * the camera of the scene.
     * The point is obtained by adding to the centroid random offsets within [-spread, spread] along two orthonormal
     * directions of the plane. Hence, its distance to the centroid is at most spread * sqrt(2), and when spread is a
     * quarter of the depth of the centroid, the point cannot reach the principal plane of the camera.
     *
     * @param randomizer randomizer.
     * @param plane      plane the point belongs to. It must contain the centroid.
     * @param centroid   point of the plane in front of the camera around which points are drawn.
     * @param spread     maximum offset along each in-plane direction with respect to the centroid.
     * @return a point of the plane in front of the camera.
     * @throws AlgebraException if the in-plane directions cannot be computed.
     */
    private static Point3D randomPointInPlane(final UniformRandomizer randomizer, final Plane plane,
                                              final Point3D centroid, final double spread) throws AlgebraException {
        // build an orthonormal basis (u, v) of the plane from its normal
        final var normal = plane.getDirectorVector();
        ArrayUtils.normalize(normal);
        final var helper = Math.abs(normal[0]) < 0.9 ? new double[]{1.0, 0.0, 0.0} : new double[]{0.0, 1.0, 0.0};
        final var u = new double[3];
        Utils.crossProduct(normal, helper, u);
        ArrayUtils.normalize(u);
        final var v = new double[3];
        Utils.crossProduct(normal, u, v);

        final var s = randomizer.nextDouble(-spread, spread);
        final var t = randomizer.nextDouble(-spread, spread);
        return new InhomogeneousPoint3D(
                centroid.getInhomX() + s * u[0] + t * v[0],
                centroid.getInhomY() + s * u[1] + t * v[1],
                centroid.getInhomZ() + s * u[2] + t * v[2]);
    }

    private static void checkIsLocked(final UPnPPointCorrespondencePinholeCameraEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setLists(null, null));
        assertThrows(LockedException.class, () -> estimator.setPlanarConfigurationAllowed(true));
        assertThrows(LockedException.class, () -> estimator.setNullspaceDimension2Allowed(true));
        assertThrows(LockedException.class, () -> estimator.setPlanarThreshold(1e9));
        assertThrows(LockedException.class, () -> estimator.setSkewness(0.0));
        assertThrows(LockedException.class, () -> estimator.setHorizontalPrincipalPoint(0.0));
        assertThrows(LockedException.class, () -> estimator.setVerticalPrincipalPoint(0.0));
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

    private static double relativeOutOfPlaneVariance(final UPnPPointCorrespondencePinholeCameraEstimator estimator)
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

    private static UPnPPointCorrespondencePinholeCameraEstimator createPlanarityEstimator(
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

        final var estimator = new UPnPPointCorrespondencePinholeCameraEstimator(points3D, points2D);
        estimator.setPlanarConfigurationAllowed(planarAllowed);
        return estimator;
    }
}
