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
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class NormalizedDistortionTest {

    private static final double ABSOLUTE_ERROR = 1e-12;

    @Test
    void constants_whenDefined_haveExpectedValues() {
        assertEquals(50, NormalizedDistortion.DEFAULT_MAX_ITERS);
        assertEquals(1e-12, NormalizedDistortion.DEFAULT_TOLERANCE, 0.0);
    }

    @Test
    void constructor_whenValidParameters_storesCopy() {
        final var parameters = new double[]{0.1};
        final var distortion = new ScaleDistortion(parameters);
        parameters[0] = 5.0;

        assertArrayEquals(new double[]{0.1}, distortion.getParameters(), 0.0);
        assertEquals(DistortionKind.DIVISION_DISTORTION, distortion.getKind());
        assertTrue(distortion.canDistort());
        assertTrue(distortion.canUndistort());
    }

    @Test
    void constructor_whenInvalidParameters_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new ScaleDistortion(null));
        assertThrows(IllegalArgumentException.class, () -> new ScaleDistortion(new double[2]));
        assertThrows(IllegalArgumentException.class, () -> new ScaleDistortion(new double[]{Double.NaN}));
        assertThrows(IllegalArgumentException.class,
                () -> new ScaleDistortion(new double[]{Double.POSITIVE_INFINITY}));
    }

    @Test
    void constructor_whenVariableNumberOfParameters_acceptsAnyLength() {
        final var distortion = new VariableDistortion(new double[]{1.0, 2.0, 3.0});

        assertEquals(3, distortion.getParameters().length);
    }

    @Test
    void getParameters_whenModifyingResult_doesNotChangeDistortion() {
        final var distortion = new ScaleDistortion(new double[]{0.1});

        distortion.getParameters()[0] = 7.0;

        assertArrayEquals(new double[]{0.1}, distortion.getParameters(), 0.0);
        assertNotSame(distortion.getParameters(), distortion.getParameters());
    }

    @Test
    void setParameters_whenValid_replacesParameters() {
        final var distortion = new ScaleDistortion(new double[]{0.1});

        distortion.setParameters(new double[]{0.3});

        assertArrayEquals(new double[]{0.3}, distortion.getParameters(), 0.0);
    }

    @Test
    void distort_whenDifferentPoints_returnsDistortedPoint() throws NotSupportedException, DistortionException {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var input = new InhomogeneousPoint2D(0.2, -0.4);
        final var output = new InhomogeneousPoint2D();

        distortion.distort(input, output);

        assertEquals(0.3, output.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.6, output.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(0.2, input.getInhomX(), 0.0);
    }

    @Test
    void distort_whenSameInstance_overwritesPoint() throws NotSupportedException, DistortionException {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new InhomogeneousPoint2D(0.2, -0.4);

        distortion.distort(point, point);

        assertEquals(0.3, point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.6, point.getInhomY(), ABSOLUTE_ERROR);
    }

    @Test
    void undistort_whenSameInstance_overwritesPoint() throws NotSupportedException, DistortionException {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new InhomogeneousPoint2D(0.3, -0.6);

        distortion.undistort(point, point);

        assertEquals(0.2, point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(-0.4, point.getInhomY(), ABSOLUTE_ERROR);
        assertEquals(50, ScaleDistortion.lastMaxIters);
        assertEquals(1e-12, ScaleDistortion.lastTolerance, 0.0);
    }

    @Test
    void undistort_whenExplicitIterationsAndTolerance_passesThem() throws NotSupportedException,
            DistortionException {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new InhomogeneousPoint2D(0.3, -0.6);

        distortion.undistort(point, point, 7, 1e-6);

        assertEquals(7, ScaleDistortion.lastMaxIters);
        assertEquals(1e-6, ScaleDistortion.lastTolerance, 0.0);
    }

    @Test
    void distort_whenPointIsNotFinite_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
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

    @Test
    void undistort_whenPointIsNotFinite_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var values = new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (final var value : values) {
            for (final var point : new Point2D[]{
                    new InhomogeneousPoint2D(value, 0.5), new InhomogeneousPoint2D(0.5, value)}) {
                final var output = new InhomogeneousPoint2D(1.0, 2.0);

                assertThrows(DistortionException.class, () -> distortion.undistort(point, output));
                assertThrows(DistortionException.class, () -> distortion.undistort(point, output, 5, 1e-6));

                assertEquals(1.0, output.getInhomX(), 0.0);
                assertEquals(2.0, output.getInhomY(), 0.0);
            }
        }
    }

    @Test
    void distortAndUndistort_whenPointIsAtInfinity_throwsDistortionException() {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new HomogeneousPoint2D(1.0, 0.0, 0.0);
        final var output = new InhomogeneousPoint2D(1.0, 2.0);

        assertThrows(DistortionException.class, () -> distortion.distort(point, output));
        assertThrows(DistortionException.class, () -> distortion.undistort(point, output));

        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);
    }

    @Test
    void distortAndUndistort_whenResultIsNotFinite_throwsDistortionExceptionAndKeepsOutput() {
        final var distortion = new ScaleDistortion(new double[]{Double.MAX_VALUE});
        final var point = new InhomogeneousPoint2D(2.0, 1.0);
        final var output = new InhomogeneousPoint2D(1.0, 2.0);

        // distorting overflows
        assertThrows(DistortionException.class, () -> distortion.distort(point, output));
        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);

        // un-distorting a huge point with a scale below one overflows
        final var shrinking = new ScaleDistortion(new double[]{-0.5});
        final var huge = new InhomogeneousPoint2D(Double.MAX_VALUE, 1.0);
        assertThrows(DistortionException.class, () -> shrinking.undistort(huge, output));
        assertEquals(1.0, output.getInhomX(), 0.0);
        assertEquals(2.0, output.getInhomY(), 0.0);
    }

    @Test
    void undistort_whenNonPositiveIterationsOrTolerance_throwsIllegalArgumentException() {
        final var distortion = new ScaleDistortion(new double[]{0.5});
        final var point = new InhomogeneousPoint2D(0.3, -0.6);

        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 0, 1e-6));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 5, 0.0));
        assertThrows(IllegalArgumentException.class, () -> distortion.undistort(point, point, 5, Double.NaN));
    }

    @Test
    void isDistortClosedForm_whenImplemented_returnsConfiguredValues() {
        final var distortion = new ScaleDistortion(new double[]{0.5});

        assertTrue(distortion.isDistortClosedForm());
        assertTrue(distortion.isUndistortClosedForm());
    }

    @Test
    void copy_whenScaleDistortion_returnsIndependentCopyWithClonedParameters() {
        final var source = new ScaleDistortion(new double[]{0.5});

        final var copy = source.copy();

        assertNotSame(source, copy);
        assertEquals(ScaleDistortion.class, copy.getClass());
        assertArrayEquals(new double[]{0.5}, copy.getParameters(), 0.0);
        copy.setParameters(new double[]{0.25});
        assertArrayEquals(new double[]{0.5}, source.getParameters(), 0.0);
    }

    @Test
    void copyFrom_whenSameClass_copiesParameters() {
        final var destination = new VariableDistortion(new double[]{1.0});
        final var source = new VariableDistortion(new double[]{1.0, 2.0, 3.0});

        destination.copyFrom(source);

        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, destination.getParameters(), 0.0);
        source.setParameters(new double[]{4.0});
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, destination.getParameters(), 0.0);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndKeepsParameters() {
        final var destination = new ScaleDistortion(new double[]{0.5});

        assertThrows(IllegalArgumentException.class,
                () -> destination.copyFrom(new VariableDistortion(new double[]{1.0})));

        assertArrayEquals(new double[]{0.5}, destination.getParameters(), 0.0);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new ScaleDistortion(new double[]{0.5});

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    @Test
    void copyTo_whenSameClass_copiesParametersIntoResult() {
        final var source = new ScaleDistortion(new double[]{0.5});
        final var result = new ScaleDistortion(new double[]{0.1});

        source.copyTo(result);

        assertArrayEquals(new double[]{0.5}, result.getParameters(), 0.0);
    }

    private static class ScaleDistortion extends NormalizedDistortion {

        private static final long serialVersionUID = 1L;

        private static int lastMaxIters;

        private static double lastTolerance;

        ScaleDistortion(final double[] parameters) {
            super(DistortionKind.DIVISION_DISTORTION, parameters);
        }

        @Override
        public ScaleDistortion copy() {
            return new ScaleDistortion(getParameters());
        }

        @Override
        public boolean isDistortClosedForm() {
            return true;
        }

        @Override
        public boolean isUndistortClosedForm() {
            return true;
        }

        @Override
        protected void distort(final double x, final double y, final double[] result) {
            final var scale = 1.0 + getParameters()[0];
            result[0] = x * scale;
            result[1] = y * scale;
        }

        @Override
        protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                                 final double[] result) {
            lastMaxIters = maxIters;
            lastTolerance = tolerance;
            final var scale = 1.0 + getParameters()[0];
            result[0] = x / scale;
            result[1] = y / scale;
        }
    }

    private static class VariableDistortion extends NormalizedDistortion {

        private static final long serialVersionUID = 1L;

        VariableDistortion(final double[] parameters) {
            super(DistortionKind.BROWN_RADIAL_DISTORTION, parameters);
        }

        @Override
        public VariableDistortion copy() {
            return new VariableDistortion(getParameters());
        }

        @Override
        public boolean isDistortClosedForm() {
            return true;
        }

        @Override
        public boolean isUndistortClosedForm() {
            return false;
        }

        @Override
        protected void distort(final double x, final double y, final double[] result) {
            result[0] = x;
            result[1] = y;
        }

        @Override
        protected void undistort(final double x, final double y, final int maxIters, final double tolerance,
                                 final double[] result) {
            result[0] = x;
            result[1] = y;
        }
    }
}
