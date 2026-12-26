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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotSupportedException;
import com.irurueta.geometry.SerializationHelper;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;

class InverseDistortionTest {

    private static final double K = -0.05;

    private static final double[][] POINTS = {{0.1, -0.2}, {0.3, 0.25}, {-0.45, 0.35}, {0.5, -0.5}, {0.0, 0.0}};

    private static final double NVM_ERROR = 1e-12;

    private static final double ITERATIVE_ERROR = 1e-9;

    /**
     * The offset methods act on the parameters of the wrapped distortion.
     */
    @Test
    void setParameters_whenTakenFromARange_setsWrappedParameters() {
        final var wrapped = new BrownConradyDistortion();
        final var distortion = new InverseDistortion(wrapped);
        final var values = new double[]{0.0, 0.1, 0.2, 0.3, 0.4, 0.5};

        distortion.setParameters(values, 1);

        assertSame(wrapped, distortion.getDistortion());
        assertEquals(5, distortion.getNumberOfParameters());
        assertArrayEquals(new double[]{0.1, 0.2, 0.3, 0.4, 0.5}, wrapped.getParameters());
        final var result = new double[6];
        distortion.parameters(result, 1);
        assertArrayEquals(values, result);
        assertThrows(IllegalArgumentException.class, () -> distortion.setParameters(values, 2));
        assertThrows(IllegalArgumentException.class, () -> distortion.parameters(result, -1));
    }

    @Test
    void constructor_whenNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new InverseDistortion(null));
    }

    @Test
    void getDistortion_whenCreated_returnsWrappedInstance() {
        final var wrapped = new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0);
        final var inverse = new InverseDistortion(wrapped);

        assertSame(wrapped, inverse.getDistortion());
    }

    @Test
    void distortAndUndistort_whenPointIsNotFinite_throwDistortionException() {
        final var wrapped = new Distortion[]{
                new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0), new RadialDistortion(K, 0.0)};
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var distortion : wrapped) {
            final var inverse = new InverseDistortion(distortion);
            for (final var value : values) {
                final var point = new InhomogeneousPoint2D(value, 0.5);
                final var output = new InhomogeneousPoint2D(1.0, 2.0);

                assertThrows(DistortionException.class, () -> inverse.distort(point, output));
                assertThrows(DistortionException.class, () -> inverse.undistort(point, output));

                assertEquals(1.0, output.getInhomX(), 0.0);
                assertEquals(2.0, output.getInhomY(), 0.0);
            }
        }
    }

    @Test
    void undistort_whenNvmConvention_matchesClosedFormula() throws NotSupportedException, DistortionException {
        final var inverse = new InverseDistortion(new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0));

        for (final var p : POINTS) {
            final var r2 = p[0] * p[0] + p[1] * p[1];
            final var result = inverse.undistort(new InhomogeneousPoint2D(p[0], p[1]));

            assertEquals(p[0] * (1.0 + K * r2), result.getInhomX(), NVM_ERROR);
            assertEquals(p[1] * (1.0 + K * r2), result.getInhomY(), NVM_ERROR);
        }
    }

    @Test
    void distort_whenNvmConvention_isInverseOfNvmFormula() throws NotSupportedException, DistortionException {
        final var inverse = new InverseDistortion(new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0));

        for (final var p : POINTS) {
            final var distorted = inverse.distort(new InhomogeneousPoint2D(p[0], p[1]));
            final var r2 = distorted.getInhomX() * distorted.getInhomX()
                    + distorted.getInhomY() * distorted.getInhomY();

            assertEquals(p[0], distorted.getInhomX() * (1.0 + K * r2), ITERATIVE_ERROR);
            assertEquals(p[1], distorted.getInhomY() * (1.0 + K * r2), ITERATIVE_ERROR);
        }
    }

    @Test
    void distortUndistort_whenRoundTrip_recoversPoint() throws NotSupportedException, DistortionException {
        final var inverse = new InverseDistortion(new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0));

        for (final var p : POINTS) {
            final var point = new InhomogeneousPoint2D(p[0], p[1]);
            final var result = inverse.undistort(inverse.distort(point));

            assertEquals(p[0], result.getInhomX(), ITERATIVE_ERROR);
            assertEquals(p[1], result.getInhomY(), ITERATIVE_ERROR);
        }
    }

    @Test
    void distort_whenDoubleInversion_behavesAsWrappedDistortion() throws NotSupportedException, DistortionException {
        final var wrapped = new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0);
        final var twice = new InverseDistortion(new InverseDistortion(wrapped));

        for (final var p : POINTS) {
            final var point = new InhomogeneousPoint2D(p[0], p[1]);
            final var expected = wrapped.distort(point);
            final var result = twice.distort(point);

            assertEquals(expected.getInhomX(), result.getInhomX(), 0.0);
            assertEquals(expected.getInhomY(), result.getInhomY(), 0.0);
        }

        assertEquals(wrapped.canDistort(), twice.canDistort());
        assertEquals(wrapped.canUndistort(), twice.canUndistort());
        assertEquals(wrapped.isDistortClosedForm(), twice.isDistortClosedForm());
        assertEquals(wrapped.isUndistortClosedForm(), twice.isUndistortClosedForm());
    }

    @Test
    void flags_whenWrappedIsBrownConrady_areSwapped() {
        final var wrapped = new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0);
        final var inverse = new InverseDistortion(wrapped);

        assertEquals(wrapped.canUndistort(), inverse.canDistort());
        assertEquals(wrapped.canDistort(), inverse.canUndistort());
        assertEquals(wrapped.isUndistortClosedForm(), inverse.isDistortClosedForm());
        assertEquals(wrapped.isDistortClosedForm(), inverse.isUndistortClosedForm());
        assertFalse(inverse.isDistortClosedForm());
        assertTrue(inverse.isUndistortClosedForm());
    }

    @Test
    void getKindAndParameters_whenWrapped_delegateToWrappedDistortion() {
        final var wrapped = new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0);
        final var inverse = new InverseDistortion(wrapped);

        assertEquals(wrapped.getKind(), inverse.getKind());
        assertArrayEquals(wrapped.getParameters(), inverse.getParameters(), 0.0);

        inverse.setParameters(new double[]{0.01, 0.02, 0.0, 0.0, 0.0});

        assertArrayEquals(new double[]{0.01, 0.02, 0.0, 0.0, 0.0}, wrapped.getParameters(), 0.0);
        assertThrows(IllegalArgumentException.class, () -> inverse.setParameters(null));
    }

    @Test
    void serializeDeserialize_whenInverseDistortion_preservesValues()
            throws IOException, ClassNotFoundException, NotSupportedException, DistortionException {
        final var inverse = new InverseDistortion(new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0));

        final var bytes = SerializationHelper.serialize(inverse);
        final var copy = SerializationHelper.<InverseDistortion>deserialize(bytes);

        assertNotSame(inverse, copy);
        assertNotSame(inverse.getDistortion(), copy.getDistortion());
        assertEquals(inverse.getKind(), copy.getKind());
        assertArrayEquals(inverse.getParameters(), copy.getParameters(), 0.0);

        final var point = new InhomogeneousPoint2D(0.3, 0.25);
        assertEquals(inverse.undistort(point).getInhomX(), copy.undistort(point).getInhomX(), 0.0);
    }

    @Test
    void copy_whenCalled_wrapsIndependentCopyOfWrappedDistortion() throws NotSupportedException,
            DistortionException {
        final var wrapped = new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0);
        final var source = new InverseDistortion(wrapped);
        final Distortion reference = source;

        final var copy = reference.copy();

        assertNotSame(source, copy);
        assertEquals(InverseDistortion.class, copy.getClass());
        final var inverseCopy = (InverseDistortion) copy;
        assertNotSame(wrapped, inverseCopy.getDistortion());
        assertEquals(BrownConradyDistortion.class, inverseCopy.getDistortion().getClass());
        assertArrayEquals(source.getParameters(), copy.getParameters(), 0.0);
        final var point = new InhomogeneousPoint2D(0.3, -0.2);
        final var expected = source.distort(point);
        final var actual = copy.distort(point);
        assertEquals(expected.getInhomX(), actual.getInhomX(), 0.0);
        assertEquals(expected.getInhomY(), actual.getInhomY(), 0.0);

        // independence in both directions
        final var originalParameters = source.getParameters();
        copy.setParameters(new double[]{0.5, 0.0, 0.0, 0.0, 0.0});
        assertArrayEquals(originalParameters, source.getParameters(), 0.0);
        source.setParameters(new double[]{0.25, 0.0, 0.0, 0.0, 0.0});
        assertEquals(0.5, copy.getParameters()[0], 0.0);
    }

    @Test
    void constructor_whenGivenInverseDistortion_stillWrapsItAndInvertsTwice() throws NotSupportedException,
            DistortionException {
        final var wrapped = new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0);
        final var inner = new InverseDistortion(wrapped);

        final var outer = new InverseDistortion(inner);

        assertSame(inner, outer.getDistortion());
        final var point = new InhomogeneousPoint2D(0.3, -0.2);
        final var expected = wrapped.distort(point);
        final var actual = outer.distort(point);
        assertEquals(expected.getInhomX(), actual.getInhomX(), 0.0);
        assertEquals(expected.getInhomY(), actual.getInhomY(), 0.0);
    }

    @Test
    void copyFrom_whenSameClass_wrapsCopyOfOtherWrappedDistortion() {
        final var previous = new BrownConradyDistortion(K, 0.0, 0.0, 0.0, 0.0);
        final var destination = new InverseDistortion(previous);
        final var otherWrapped = new DivisionDistortion(-0.2);
        final var other = new InverseDistortion(otherWrapped);

        destination.copyFrom(other);

        assertNotSame(otherWrapped, destination.getDistortion());
        assertEquals(DivisionDistortion.class, destination.getDistortion().getClass());
        assertArrayEquals(new double[]{-0.2}, destination.getParameters(), 0.0);
        assertArrayEquals(new double[]{K, 0.0, 0.0, 0.0, 0.0}, previous.getParameters(), 0.0);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsState() {
        final var wrapped = new DivisionDistortion(-0.2);
        final var destination = new InverseDistortion(wrapped);

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(new DivisionDistortion()));

        assertSame(wrapped, destination.getDistortion());
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new InverseDistortion(new DivisionDistortion(-0.2));

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_keepsEquivalentState() {
        final var destination = new InverseDistortion(new DivisionDistortion(-0.2));

        destination.copyFrom(destination);

        assertArrayEquals(new double[]{-0.2}, destination.getParameters(), 0.0);
    }

    @Test
    void copyTo_whenSameClass_copiesStateIntoResult() {
        final var source = new InverseDistortion(new DivisionDistortion(-0.2));
        final var result = new InverseDistortion(new DivisionDistortion(0.1));

        source.copyTo(result);

        assertArrayEquals(new double[]{-0.2}, result.getParameters(), 0.0);
        assertNotSame(source.getDistortion(), result.getDistortion());
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new InverseDistortion(new DivisionDistortion(-0.2));

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }
}
