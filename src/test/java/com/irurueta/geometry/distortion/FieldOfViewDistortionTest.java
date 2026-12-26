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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class FieldOfViewDistortionTest {

    private static final double OMEGA = 0.9;

    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Reference values generated with pycolmap 3.13.0 (FOV camera model, focal length 1, principal point 0,
     * omega = 0.9). Each row is: undistorted x, y and distorted x, y.
     */
    private static final double[][] REFERENCE = {
            {0.1, -0.2, 0.10572094106282615, -0.2114418821256523},
            {0.3, 0.25, 0.307942679846033, 0.2566188998716942},
            {-0.45, 0.35, -0.44153932075169844, 0.3434194716957654},
            {0.5, -0.5, 0.4708724169229424, -0.4708724169229424},
            {-0.6, -0.4, -0.5625481516837417, -0.3750321011224945},
            {1.2, 0.9, 0.8593580569228232, 0.6445185426921174}
    };

    /**
     * Parameters set from a range of an array are the ones of a distortion built with them, including any cached
     * value, and they can be copied back into a range of another array.
     *
     * @throws Exception never expected.
     */
    @Test
    void setParameters_whenTakenFromARange_matchesFreshInstance() throws Exception {
        final var values = new double[]{0.9};
        final var source = new double[values.length + 3];
        System.arraycopy(values, 0, source, 2, values.length);
        final var distortion = new FieldOfViewDistortion();

        distortion.setParameters(source, 2);
        source[2] = 0.0;

        final var expected = new FieldOfViewDistortion(values);
        assertEquals(values.length, distortion.getNumberOfParameters());
        assertArrayEquals(values, distortion.getParameters());
        assertEquals(expected.getOmega(), distortion.getOmega());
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
     * The range of the field of view is also validated when it is set from a range of an array.
     *
     * @param omega invalid value.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-0.1, Math.PI, Double.NaN, Double.POSITIVE_INFINITY})
    void setParameters_whenOmegaInARangeIsInvalid_throwsIllegalArgumentException(final double omega) {
        final var distortion = new FieldOfViewDistortion(0.5);

        assertThrows(IllegalArgumentException.class,
                () -> distortion.setParameters(new double[]{0.0, omega}, 1));

        assertEquals(0.5, distortion.getOmega());
    }

    @Test
    void constructor_whenNoArguments_hasZeroParameters() {
        final var distortion = new FieldOfViewDistortion();

        assertEquals(0.0, distortion.getOmega(), 0.0);
        assertArrayEquals(new double[]{0.0}, distortion.getParameters(), 0.0);
    }

    @Test
    void constructor_whenOmega_setsOmega() {
        final var distortion = new FieldOfViewDistortion(OMEGA);

        assertEquals(OMEGA, distortion.getOmega(), 0.0);
    }

    @Test
    void constructor_whenArray_setsOmegaAndCopiesArray() {
        final var parameters = new double[]{OMEGA};
        final var distortion = new FieldOfViewDistortion(parameters);
        parameters[0] = 1.0;

        assertEquals(OMEGA, distortion.getOmega(), 0.0);
    }

    @Test
    void constructor_whenInvalidOmega_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new FieldOfViewDistortion(-1e-3));
        assertThrows(IllegalArgumentException.class, () -> new FieldOfViewDistortion(Math.PI));
        assertThrows(IllegalArgumentException.class, () -> new FieldOfViewDistortion(4.0));
        assertThrows(IllegalArgumentException.class, () -> new FieldOfViewDistortion(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new FieldOfViewDistortion(Double.POSITIVE_INFINITY));
    }

    @Test
    void constructor_whenWrongArray_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new FieldOfViewDistortion((double[]) null));
        assertThrows(IllegalArgumentException.class, () -> new FieldOfViewDistortion(new double[0]));
        assertThrows(IllegalArgumentException.class, () -> new FieldOfViewDistortion(new double[2]));
    }

    @Test
    void setOmega_whenValid_replacesOmega() {
        final var distortion = new FieldOfViewDistortion();

        distortion.setOmega(OMEGA);

        assertEquals(OMEGA, distortion.getOmega(), 0.0);
    }

    @Test
    void setOmega_whenInvalid_throwsIllegalArgumentExceptionAndKeepsValue() {
        final var distortion = new FieldOfViewDistortion(OMEGA);

        assertThrows(IllegalArgumentException.class, () -> distortion.setOmega(-1.0));
        assertThrows(IllegalArgumentException.class, () -> distortion.setOmega(Math.PI));

        assertEquals(OMEGA, distortion.getOmega(), 0.0);
    }

    @Test
    void setParameters_whenValid_replacesOmega() {
        final var distortion = new FieldOfViewDistortion();

        distortion.setParameters(new double[]{OMEGA});

        assertArrayEquals(new double[]{OMEGA}, distortion.getParameters(), 0.0);
    }

    @Test
    void setParameters_whenWrongLength_throwsIllegalArgumentException() {
        final var distortion = new FieldOfViewDistortion();

        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(null));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(new double[2]));
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(new double[]{Double.NaN}));
    }

    @Test
    void getKind_whenCalled_returnsFieldOfView() {
        assertEquals(DistortionKind.FIELD_OF_VIEW_DISTORTION, new FieldOfViewDistortion().getKind());
    }

    @Test
    void isClosedForm_whenCalled_returnsTrueForBothDirections() {
        final var distortion = new FieldOfViewDistortion(OMEGA);

        assertTrue(distortion.isDistortClosedForm());
        assertTrue(distortion.isUndistortClosedForm());
        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
    }

    @Test
    void distort_whenReferenceValues_matchesColmap() throws NotSupportedException, DistortionException {
        final var distortion = new FieldOfViewDistortion(OMEGA);

        for (final var row : REFERENCE) {
            final var result = distortion.distort(new InhomogeneousPoint2D(row[0], row[1]));

            assertEquals(row[2], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(row[3], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void undistort_whenReferenceValues_recoversUndistortedPoint() throws NotSupportedException, DistortionException {
        final var distortion = new FieldOfViewDistortion(OMEGA);

        for (final var row : REFERENCE) {
            final var result = distortion.undistort(new InhomogeneousPoint2D(row[2], row[3]));

            assertEquals(row[0], result.getInhomX(), ABSOLUTE_ERROR);
            assertEquals(row[1], result.getInhomY(), ABSOLUTE_ERROR);
        }
    }

    @Test
    void undistort_whenRoundTripOnGrid_recoversPoints() throws NotSupportedException, DistortionException {
        final var distortion = new FieldOfViewDistortion(OMEGA);

        for (var i = -10; i <= 10; i++) {
            for (var j = -10; j <= 10; j++) {
                final var x = i * 0.1;
                final var y = j * 0.1;
                final var distorted = distortion.distort(new InhomogeneousPoint2D(x, y));
                final var undistorted = distortion.undistort(distorted);

                assertEquals(x, undistorted.getInhomX(), 1e-12);
                assertEquals(y, undistorted.getInhomY(), 1e-12);
            }
        }
    }

    @Test
    void distortAndUndistort_whenOmegaIsZero_areIdentity() throws NotSupportedException, DistortionException {
        final var distortion = new FieldOfViewDistortion();
        final var point = new InhomogeneousPoint2D(0.3, -0.4);

        final var distorted = distortion.distort(point);
        final var undistorted = distortion.undistort(point);

        assertEquals(0.3, distorted.getInhomX(), 0.0);
        assertEquals(-0.4, distorted.getInhomY(), 0.0);
        assertEquals(0.3, undistorted.getInhomX(), 0.0);
        assertEquals(-0.4, undistorted.getInhomY(), 0.0);
    }

    @Test
    void distortAndUndistort_whenOmegaIsVerySmall_areAlmostIdentity() throws NotSupportedException,
            DistortionException {
        final var distortion = new FieldOfViewDistortion(1e-9);
        final var point = new InhomogeneousPoint2D(0.3, -0.4);

        final var distorted = distortion.distort(point);
        final var undistorted = distortion.undistort(point);

        assertEquals(0.3, distorted.getInhomX(), 1e-15);
        assertEquals(-0.4, distorted.getInhomY(), 1e-15);
        assertEquals(0.3, undistorted.getInhomX(), 1e-15);
        assertEquals(-0.4, undistorted.getInhomY(), 1e-15);
    }

    @Test
    void distortAndUndistort_whenRadiusIsVerySmall_scaleByLimitRatio() throws NotSupportedException,
            DistortionException {
        final var distortion = new FieldOfViewDistortion(OMEGA);
        final var limit = 2.0 * Math.tan(OMEGA / 2.0) / OMEGA;
        final var point = new InhomogeneousPoint2D(1e-9, 0.0);

        final var distorted = distortion.distort(point);
        final var undistorted = distortion.undistort(distorted);

        assertEquals(1e-9 * limit, distorted.getInhomX(), 1e-9 * 1e-12);
        assertEquals(0.0, distorted.getInhomY(), 0.0);
        assertEquals(1e-9, undistorted.getInhomX(), 1e-9 * 1e-12);
        assertEquals(0.0, undistorted.getInhomY(), 0.0);
    }

    @Test
    void distortAndUndistort_whenOrigin_returnOrigin() throws NotSupportedException, DistortionException {
        final var distortion = new FieldOfViewDistortion(OMEGA);
        final var origin = new InhomogeneousPoint2D(0.0, 0.0);

        final var distorted = distortion.distort(origin);
        final var undistorted = distortion.undistort(origin);

        assertEquals(0.0, distorted.getInhomX(), 0.0);
        assertEquals(0.0, distorted.getInhomY(), 0.0);
        assertEquals(0.0, undistorted.getInhomX(), 0.0);
        assertEquals(0.0, undistorted.getInhomY(), 0.0);
    }

    @Test
    void undistort_whenBeyondFieldOfView_throwsDistortionException() {
        final var distortion = new FieldOfViewDistortion(1.0);

        // r_d omega = pi / 2 exactly
        assertThrows(DistortionException.class,
                () -> distortion.undistort(new InhomogeneousPoint2D(Math.PI / 2.0, 0.0)));
        assertThrows(DistortionException.class, () -> distortion.undistort(new InhomogeneousPoint2D(2.0, 2.0)));
    }

    @Test
    void distortAndUndistort_whenNotFinitePoint_throwsDistortionException() {
        final var distortion = new FieldOfViewDistortion(OMEGA);
        final var point = new InhomogeneousPoint2D(Double.NaN, 0.0);

        assertThrows(DistortionException.class, () -> distortion.distort(point));
        assertThrows(DistortionException.class, () -> distortion.undistort(point));
    }

    @Test
    void undistort_whenIterationsAndTolerance_ignoresThem() throws NotSupportedException, DistortionException {
        final var distortion = new FieldOfViewDistortion(OMEGA);
        final var distorted = new InhomogeneousPoint2D(REFERENCE[0][2], REFERENCE[0][3]);
        final var undistorted = new InhomogeneousPoint2D();

        distortion.undistort(distorted, undistorted, 1, 1e-3);

        assertEquals(REFERENCE[0][0], undistorted.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(REFERENCE[0][1], undistorted.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void serialize_whenDeserialized_keepsParameters() throws IOException, ClassNotFoundException {
        final var distortion1 = new FieldOfViewDistortion(OMEGA);

        final var bytes = SerializationHelper.serialize(distortion1);
        final var distortion2 = SerializationHelper.<FieldOfViewDistortion>deserialize(bytes);

        assertEquals(DistortionKind.FIELD_OF_VIEW_DISTORTION, distortion2.getKind());
        assertArrayEquals(distortion1.getParameters(), distortion2.getParameters(), 0.0);
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionException() {
        final var distortions = new Distortion[]{
                new FieldOfViewDistortion(OMEGA)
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
                new FieldOfViewDistortion(OMEGA)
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
                new FieldOfViewDistortion(OMEGA)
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
    void distort_whenHugePoint_returnsRightFinitePoint() throws NotSupportedException, DistortionException {
        final var distortion = new FieldOfViewDistortion(OMEGA);
        final var point = new InhomogeneousPoint2D(1e200, 0.0);
        final var result = new InhomogeneousPoint2D();

        distortion.distort(point, result);

        assertEquals(1.74533, result.getInhomX(), 1e-5);
        assertEquals(0.0, result.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void copy_whenCalled_returnsEqualIndependentInstance() throws NotSupportedException, DistortionException {
        final var source = new FieldOfViewDistortion(new double[]{0.9});
        final Distortion reference = source;

        final var copy = reference.copy();

        assertNotSame(source, copy);
        assertEquals(FieldOfViewDistortion.class, copy.getClass());
        assertEquals(source.getKind(), copy.getKind());
        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);

        // independence in both directions
        final var sourceParameters = source.getParameters();
        final var copyParameters = copy.getParameters();
        copy.setParameters(new double[]{1.2});
        assertArrayEquals(sourceParameters, source.getParameters(), 0.0);
        source.setParameters(new double[]{1.2});
        copy.setParameters(copyParameters);
        assertArrayEquals(copyParameters, copy.getParameters(), 0.0);
    }

    @Test
    void constructor_whenCopyingInstance_copiesState() throws NotSupportedException, DistortionException {
        final var source = new FieldOfViewDistortion(new double[]{0.9});

        final var copy = new FieldOfViewDistortion(source);

        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        assertSameMapping(source, copy);
    }

    @Test
    void constructor_whenCopyingNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new FieldOfViewDistortion((FieldOfViewDistortion) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesStateAndCachedValues() throws NotSupportedException, DistortionException {
        final var source = new FieldOfViewDistortion(new double[]{0.9});
        final var other = new FieldOfViewDistortion(new double[]{1.2});

        source.copyFrom(other);

        assertArrayEquals(other.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(source, other);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState()
            throws NotSupportedException, DistortionException {
        final var source = new FieldOfViewDistortion(new double[]{0.9});
        final var expected = new FieldOfViewDistortion(new double[]{0.9});
        final Distortion different = new BrownConradyDistortion();

        assertThrows(IllegalArgumentException.class, () -> source.copyFrom(different));

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var source = new FieldOfViewDistortion(new double[]{0.9});

        assertThrows(NullPointerException.class, () -> source.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() throws NotSupportedException, DistortionException {
        final var source = new FieldOfViewDistortion(new double[]{0.9});
        final var expected = new FieldOfViewDistortion(new double[]{0.9});

        source.copyFrom(source);

        assertArrayEquals(expected.getParameters(), source.getParameters(), 0.0);
        assertSameMapping(expected, source);
    }

    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() throws NotSupportedException, DistortionException {
        final var source = new FieldOfViewDistortion(new double[]{0.9});
        final var result = new FieldOfViewDistortion(new double[]{1.2});

        source.copyTo(result);

        assertArrayEquals(source.getParameters(), result.getParameters(), 0.0);
        assertSameMapping(source, result);
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsResult() {
        final var source = new FieldOfViewDistortion(new double[]{0.9});
        final Distortion result = new BrownConradyDistortion();
        final var expected = result.getParameters();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertArrayEquals(expected, result.getParameters(), 0.0);
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new FieldOfViewDistortion(new double[]{0.9});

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
