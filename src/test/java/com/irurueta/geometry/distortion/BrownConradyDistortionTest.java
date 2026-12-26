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
package com.irurueta.geometry.distortion;

import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.SerializationHelper;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link BrownConradyDistortion}.
 */
class BrownConradyDistortionTest {

    /**
     * Radial coefficient k1.
     */
    private static final double K1 = -0.28;

    /**
     * Radial coefficient k2.
     */
    private static final double K2 = 0.09;

    /**
     * Tangential coefficient p1.
     */
    private static final double P1 = 0.0012;

    /**
     * Tangential coefficient p2.
     */
    private static final double P2 = -0.0008;

    /**
     * Radial coefficient k3.
     */
    private static final double K3 = -0.012;

    /**
     * Radial coefficient k1 of the COLMAP RADIAL reference.
     */
    private static final double RADIAL_K1 = -0.25;

    /**
     * Radial coefficient k2 of the COLMAP RADIAL reference.
     */
    private static final double RADIAL_K2 = 0.08;

    /**
     * Tolerance of the reference values.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Tolerance of the round trips.
     */
    private static final double ROUND_TRIP_ERROR = 1e-10;

    /**
     * Number of parameters.
     */
    private static final int NUM_PARAMETERS = 5;

    /**
     * Largest coordinate of the round trip grid.
     */
    private static final double GRID_LIMIT = 0.7;

    /**
     * Step of the round trip grid.
     */
    private static final double GRID_STEP = 0.1;

    /**
     * Undistorted points of the reference values.
     */
    private static final double[][] UNDISTORTED = {
            {0.1, -0.2}, {0.3, 0.25}, {-0.45, 0.35}, {0.5, -0.5}, {-0.6, -0.4}};

    /**
     * Distorted points of the OpenCV 4.14.0 reference values.
     */
    private static final double[][] BROWN_DISTORTED = {
            {0.09851835, -0.1970567}, {0.28771915106875, 0.24005062589062498},
            {-0.414104440625, 0.322269009375}, {0.4391, -0.4389}, {-0.5266452224, -0.3501954816}};

    /**
     * Distorted points of the COLMAP 3.13.0 RADIAL reference values.
     */
    private static final double[][] RADIAL_DISTORTED = {
            {0.09877, -0.19754}, {0.28912065, 0.240933875}, {-0.41724, 0.32452}, {0.4475, -0.4475},
            {-0.5349792, -0.3566528}};

    /**
     * Parameters set from a range of an array are the ones of a distortion built with them, including any cached
     * value, and they can be copied back into a range of another array.
     *
     * @throws Exception never expected.
     */
    @Test
    void setParameters_whenTakenFromARange_matchesFreshInstance() throws Exception {
        final var values = new double[]{-0.2, 0.05, 0.001, -0.002, 0.01};
        final var source = new double[values.length + 3];
        System.arraycopy(values, 0, source, 2, values.length);
        final var distortion = new BrownConradyDistortion();

        distortion.setParameters(source, 2);
        source[2] = 0.0;

        final var expected = new BrownConradyDistortion(values);
        assertEquals(values.length, distortion.getNumberOfParameters());
        assertArrayEquals(values, distortion.getParameters());
        assertEquals(expected.getK1(), distortion.getK1());
        assertEquals(expected.getK2(), distortion.getK2());
        assertEquals(expected.getP1(), distortion.getP1());
        assertEquals(expected.getP2(), distortion.getP2());
        assertEquals(expected.getK3(), distortion.getK3());
        final var point = new InhomogeneousPoint2D(0.2, -0.15);
        final var distorted = distortion.distort(point);
        final var expectedDistorted = expected.distort(point);
        assertEquals(expectedDistorted.getInhomX(), distorted.getInhomX());
        assertEquals(expectedDistorted.getInhomY(), distorted.getInhomY());
        final var undistorted = distortion.undistort(distorted);
        final var expectedUndistorted = expected.undistort(expectedDistorted);
        assertEquals(expectedUndistorted.getInhomX(), undistorted.getInhomX());
        assertEquals(expectedUndistorted.getInhomY(), undistorted.getInhomY());

        final var result = new double[values.length + 2];
        distortion.parameters(result, 1);
        assertEquals(0.0, result[0]);
        assertArrayEquals(values, Arrays.copyOfRange(result, 1, values.length + 1));
        assertEquals(0.0, result[values.length + 1]);
    }

    /**
     * Checks the constructors.
     */
    @Test
    void constructor_whenDefault_hasZeroParametersAndKind() {
        final var distortion = new BrownConradyDistortion();

        assertArrayEquals(new double[NUM_PARAMETERS], distortion.getParameters(), 0.0);
        assertEquals(DistortionKind.BROWN_CONRADY_DISTORTION, distortion.getKind());
    }

    /**
     * Checks the constructor with named parameters.
     */
    @Test
    void constructor_whenNamedParameters_storesThemInOrder() {
        final var distortion = new BrownConradyDistortion(K1, K2, P1, P2, K3);

        assertArrayEquals(new double[]{K1, K2, P1, P2, K3}, distortion.getParameters(), 0.0);
    }

    /**
     * Checks the constructor with an array and its copy.
     */
    @Test
    void constructor_whenArray_storesCopy() {
        final var parameters = new double[]{K1, K2, P1, P2, K3};
        final var distortion = new BrownConradyDistortion(parameters);
        parameters[0] = 1.0;

        assertArrayEquals(new double[]{K1, K2, P1, P2, K3}, distortion.getParameters(), 0.0);
    }

    /**
     * Checks that arrays of a wrong length, null or non finite values are rejected.
     */
    @Test
    void constructor_whenInvalidArray_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new BrownConradyDistortion((double[]) null));
        assertThrows(IllegalArgumentException.class, () -> new BrownConradyDistortion(new double[4]));
        assertThrows(IllegalArgumentException.class, () -> new BrownConradyDistortion(new double[6]));
        assertThrows(IllegalArgumentException.class,
                () -> new BrownConradyDistortion(Double.NaN, K2, P1, P2, K3));
    }

    /**
     * Checks getters and setters.
     */
    @Test
    void accessors_whenSet_returnValues() {
        final var distortion = new BrownConradyDistortion();

        distortion.setK1(K1);
        distortion.setK2(K2);
        distortion.setP1(P1);
        distortion.setP2(P2);
        distortion.setK3(K3);

        assertEquals(K1, distortion.getK1(), 0.0);
        assertEquals(K2, distortion.getK2(), 0.0);
        assertEquals(P1, distortion.getP1(), 0.0);
        assertEquals(P2, distortion.getP2(), 0.0);
        assertEquals(K3, distortion.getK3(), 0.0);
        assertArrayEquals(new double[]{K1, K2, P1, P2, K3}, distortion.getParameters(), 0.0);
    }

    /**
     * Checks that setters reject non finite values and keep the previous value.
     */
    @Test
    void setK1_whenNotFinite_throwsIllegalArgumentException() {
        final var distortion = new BrownConradyDistortion(K1, K2, P1, P2, K3);

        assertThrows(IllegalArgumentException.class, () -> distortion.setK1(Double.POSITIVE_INFINITY));
        assertEquals(K1, distortion.getK1(), 0.0);
    }

    /**
     * Checks setParameters with a wrong length.
     */
    @Test
    void setParameters_whenWrongLength_throwsIllegalArgumentException() {
        final var distortion = new BrownConradyDistortion();

        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(new double[3]));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null));
    }

    /**
     * Checks the closed form flags.
     */
    @Test
    void closedFormFlags_whenQueried_distortIsClosedFormAndUndistortIsNot() {
        final var distortion = new BrownConradyDistortion();

        assertTrue(distortion.isDistortClosedForm());
        assertFalse(distortion.isUndistortClosedForm());
        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
    }

    /**
     * Checks distortion against OpenCV 4.14.0 values (projectPoints, focal length 1, principal point 0).
     */
    @Test
    void distort_whenReferencePoints_matchesOpenCv() throws NotSupportedException, DistortionException {
        final var distortion = new BrownConradyDistortion(K1, K2, P1, P2, K3);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var result = distortion.distort(new InhomogeneousPoint2D(UNDISTORTED[i][0], UNDISTORTED[i][1]));

            assertEquals(BROWN_DISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(BROWN_DISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks un-distortion against OpenCV 4.14.0 values (undistortPoints).
     */
    @Test
    void undistort_whenReferencePoints_matchesOpenCv() throws NotSupportedException, DistortionException {
        final var distortion = new BrownConradyDistortion(K1, K2, P1, P2, K3);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var result = distortion.undistort(new InhomogeneousPoint2D(BROWN_DISTORTED[i][0],
                    BROWN_DISTORTED[i][1]));

            assertEquals(UNDISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(UNDISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that without tangential terms the COLMAP 3.13.0 RADIAL values are obtained when distorting.
     */
    @Test
    void distort_whenTangentialIsZero_matchesColmapRadial() throws NotSupportedException, DistortionException {
        final var distortion = new BrownConradyDistortion(RADIAL_K1, RADIAL_K2, 0.0, 0.0, 0.0);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var result = distortion.distort(new InhomogeneousPoint2D(UNDISTORTED[i][0], UNDISTORTED[i][1]));

            assertEquals(RADIAL_DISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(RADIAL_DISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that without tangential terms the COLMAP 3.13.0 RADIAL values are obtained when un-distorting.
     */
    @Test
    void undistort_whenTangentialIsZero_matchesColmapRadial() throws NotSupportedException, DistortionException {
        final var distortion = new BrownConradyDistortion(RADIAL_K1, RADIAL_K2, 0.0, 0.0, 0.0);

        for (var i = 0; i < UNDISTORTED.length; i++) {
            final var result = distortion.undistort(new InhomogeneousPoint2D(RADIAL_DISTORTED[i][0],
                    RADIAL_DISTORTED[i][1]));

            assertEquals(UNDISTORTED[i][0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(UNDISTORTED[i][1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that un-distorting a distorted point on a grid returns the original point.
     */
    @Test
    void undistort_whenDistortedGridPoints_roundTripsToOriginal() throws NotSupportedException,
            DistortionException {
        final var distortion = new BrownConradyDistortion(K1, K2, P1, P2, K3);

        final var steps = (int) Math.round(2.0 * GRID_LIMIT / GRID_STEP);
        for (var i = 0; i <= steps; i++) {
            for (var j = 0; j <= steps; j++) {
                final var x = -GRID_LIMIT + i * GRID_STEP;
                final var y = -GRID_LIMIT + j * GRID_STEP;

                final var distorted = distortion.distort(new InhomogeneousPoint2D(x, y));
                final var result = distortion.undistort(distorted);

                assertEquals(x, result.getInhomX(), ROUND_TRIP_ERROR);
                assertEquals(y, result.getInhomY(), ROUND_TRIP_ERROR);
            }
        }
    }

    /**
     * Checks that zero parameters leave points unchanged.
     */
    @Test
    void distort_whenParametersAreZero_returnsSamePoint() throws NotSupportedException, DistortionException {
        final var distortion = new BrownConradyDistortion();
        final var point = new InhomogeneousPoint2D(0.3, -0.4);

        final var distorted = distortion.distort(point);
        final var undistorted = distortion.undistort(point);

        assertEquals(0.3, distorted.getInhomX(), 0.0);
        assertEquals(-0.4, distorted.getInhomY(), 0.0);
        assertEquals(0.3, undistorted.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.4, undistorted.getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the origin is mapped to the origin in both directions.
     */
    @Test
    void distort_whenOrigin_mapsToOrigin() throws NotSupportedException, DistortionException {
        final var distortion = new BrownConradyDistortion(K1, K2, P1, P2, K3);
        final var origin = new InhomogeneousPoint2D(0.0, 0.0);

        final var distorted = distortion.distort(origin);
        final var undistorted = distortion.undistort(origin);

        assertEquals(0.0, distorted.getInhomX(), 0.0);
        assertEquals(0.0, distorted.getInhomY(), 0.0);
        assertEquals(0.0, undistorted.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, undistorted.getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that a distorted point that is not the image of any point of the branch of the origin cannot be
     * un-distorted: the image of the fold is 0.424, so 0.6 is only the image of a point of the outer branch.
     */
    @Test
    void undistort_whenPointIsImageOfOuterBranchOnly_throwsDistortionException() {
        final var distortion = new BrownConradyDistortion(-1.0, 0.4, 0.0, 0.0, 0.0);
        final var point = new InhomogeneousPoint2D(0.6, 0.0);

        assertThrows(DistortionException.class, () -> distortion.undistort(point));
    }

    /**
     * Checks that a point inside the fold whose distorted point is beyond the fold is un-distorted.
     */
    @Test
    void undistort_whenDistortedPointIsBeyondFold_returnsOriginalPoint()
            throws NotSupportedException, DistortionException {
        final var distortion = new BrownConradyDistortion(0.5, -0.3, 0.0, 0.0, 0.0);
        final var point = new InhomogeneousPoint2D(1.1, 0.0);

        final var distorted = distortion.distort(point);
        final var undistorted = distortion.undistort(distorted);

        assertEquals(1.1, undistorted.getInhomX(), 1e-9);
        assertEquals(0.0, undistorted.getInhomY(), 1e-9);
    }

    /**
     * Checks that a point beyond the fold of the model cannot be un-distorted.
     */
    @Test
    void undistort_whenPointBeyondFold_throwsDistortionException() {
        final var distortion = new BrownConradyDistortion(-1.0, 0.0, 0.0, 0.0, 0.0);
        final var point = new InhomogeneousPoint2D(5.0, 0.0);

        assertThrows(DistortionException.class, () -> distortion.undistort(point));
    }

    /**
     * Checks serialization.
     */
    @Test
    void serialization_whenSerializedAndDeserialized_keepsParameters() throws IOException, ClassNotFoundException {
        final var distortion1 = new BrownConradyDistortion(K1, K2, P1, P2, K3);

        final var bytes = SerializationHelper.serialize(distortion1);
        final var distortion2 = SerializationHelper.<BrownConradyDistortion>deserialize(bytes);

        assertArrayEquals(distortion1.getParameters(), distortion2.getParameters(), 0.0);
        assertEquals(distortion1.getKind(), distortion2.getKind());
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new BrownConradyDistortion(K1, K2, P1, P2, K3),
                new BrownConradyDistortion(RADIAL_K1, RADIAL_K2, 0.0, 0.0, 0.0)
        };
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var distortion : distortions) {
            for (final var value : values) {
                for (final var point : new Point2D[]{
                        new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                    final var output = new InhomogeneousPoint2D(1.0, 2.0);

                    assertThrows(DistortionException.class, () -> distortion.distort(point, output));

                    assertEquals(1.0, output.getInhomX(), 0.0);
                    assertEquals(2.0, output.getInhomY(), 0.0);
                }
            }
        }
    }

    @Test
    void undistort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new BrownConradyDistortion(K1, K2, P1, P2, K3),
                new BrownConradyDistortion(RADIAL_K1, RADIAL_K2, 0.0, 0.0, 0.0)
        };
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var distortion : distortions) {
            for (final var value : values) {
                for (final var point : new Point2D[]{
                        new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                    final var output = new InhomogeneousPoint2D(1.0, 2.0);

                    assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

                    assertEquals(1.0, output.getInhomX(), 0.0);
                    assertEquals(2.0, output.getInhomY(), 0.0);
                }
            }
        }
    }

    @Test
    void distortAndUndistort_whenPointIsAtInfinity_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new BrownConradyDistortion(K1, K2, P1, P2, K3),
                new BrownConradyDistortion(RADIAL_K1, RADIAL_K2, 0.0, 0.0, 0.0)
        };
        final var point = new HomogeneousPoint2D(1.0, 0.0, 0.0);
        for (final var distortion : distortions) {
            final var output = new InhomogeneousPoint2D(1.0, 2.0);

            assertThrows(DistortionException.class, () -> distortion.distort(point, output));
            assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

            assertEquals(1.0, output.getInhomX(), 0.0);
            assertEquals(2.0, output.getInhomY(), 0.0);
        }
    }

    @Test
    void distort_whenResultOverflows_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new BrownConradyDistortion(K1, K2, P1, P2, K3),
                new BrownConradyDistortion(RADIAL_K1, RADIAL_K2, 0.0, 0.0, 0.0)
        };
        for (final var distortion : distortions) {
            final var point = new InhomogeneousPoint2D(1e200, 0.0);
            final var output = new InhomogeneousPoint2D(1.0, 2.0);

            assertThrows(DistortionException.class, () -> distortion.distort(point, output));

            assertEquals(1.0, output.getInhomX(), 0.0);
            assertEquals(2.0, output.getInhomY(), 0.0);
        }
    }

    @Test
    void copy_whenCalled_returnsEqualIndependentInstance() throws NotSupportedException, DistortionException {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});
        final Distortion reference = source;

        final var copy = reference.copy();

        assertNotSame(source, copy);
        assertEquals(BrownConradyDistortion.class, copy.getClass());
        assertEquals(source.getKind(), copy.getKind());
        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);

        // independence in both directions
        final var sourceParameters = source.getParameters();
        final var copyParameters = copy.getParameters();
        copy.setParameters(new double[]{0.2, 0.01, -0.001, 0.003, 0.0});
        assertArrayEquals(sourceParameters, source.getParameters(), 0.0);
        source.setParameters(new double[]{0.2, 0.01, -0.001, 0.003, 0.0});
        copy.setParameters(copyParameters);
        assertArrayEquals(copyParameters, copy.getParameters(), 0.0);
    }

    @Test
    void constructor_whenCopyingInstance_copiesState() throws NotSupportedException, DistortionException {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});

        final var copy = new BrownConradyDistortion(source);

        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);
    }

    @Test
    void constructor_whenCopyingNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new BrownConradyDistortion((BrownConradyDistortion) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesStateAndCachedValues() throws NotSupportedException, DistortionException {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});
        final var other = new BrownConradyDistortion(new double[]{0.2, 0.01, -0.001, 0.003, 0.0});

        source.copyFrom(other);

        assertArrayEquals(other.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(source, other);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState()
            throws NotSupportedException, DistortionException {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});
        final var expected = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});
        final Distortion different = new DivisionDistortion();

        assertThrows(IllegalArgumentException.class, () -> source.copyFrom(different));

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});

        assertThrows(NullPointerException.class, () -> source.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() throws NotSupportedException, DistortionException {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});
        final var expected = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});

        source.copyFrom(source);

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() throws NotSupportedException, DistortionException {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});
        final var result = new BrownConradyDistortion(new double[]{0.2, 0.01, -0.001, 0.003, 0.0});

        source.copyTo(result);

        assertArrayEquals(source.getParameters(), result.getParameters(), 0.0);
        assertSameMapping(source, result);
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsResult() {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});
        final Distortion result = new DivisionDistortion();
        final var expected = result.getParameters();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertArrayEquals(expected, result.getParameters(), 0.0);
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new BrownConradyDistortion(new double[]{0.1, -0.02, 0.001, 0.002, 0.003});

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    private static void assertSameMapping(final Distortion expected, final Distortion actual)
            throws NotSupportedException, DistortionException {
        final var point = new InhomogeneousPoint2D(0.3, -0.2);
        final var expectedDistorted = expected.distort(point);
        final var actualDistorted = actual.distort(point);
        assertEquals(expectedDistorted.getInhomX(), actualDistorted.getInhomX(), 0.0);
        assertEquals(expectedDistorted.getInhomY(), actualDistorted.getInhomY(), 0.0);

        final var expectedUndistorted = expected.undistort(expectedDistorted);
        final var actualUndistorted = actual.undistort(actualDistorted);
        assertEquals(expectedUndistorted.getInhomX(), actualUndistorted.getInhomX(), 0.0);
        assertEquals(expectedUndistorted.getInhomY(), actualUndistorted.getInhomY(), 0.0);
    }
}
