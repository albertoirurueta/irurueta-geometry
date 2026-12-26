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
package com.irurueta.geometry;

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.DivisionDistortion;
import com.irurueta.geometry.distortion.FieldOfViewDistortion;
import com.irurueta.geometry.distortion.InverseDistortion;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.sun.management.ThreadMXBean;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.lang.management.ManagementFactory;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Tests for the interpolation of distortions and distorted pinhole cameras with {@link GeometryInterpolator},
 * {@link KeyframeType} and {@link KeyframeTrack}.
 */
class DistortionInterpolationTest {

    /**
     * Tolerance for computed values.
     */
    private static final double ERROR = 1e-12;

    /**
     * Tolerance for values of cameras.
     */
    private static final double CAMERA_ERROR = 1e-9;

    /**
     * Interpolation factor halfway between both values.
     */
    private static final double HALF = 0.5;

    /**
     * Every model is interpolated linearly, exactly at both ends, without modifying the arguments.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenDistortions_givesEndsAndMiddle(final DistortionKind kind) {
        for (final var inverse : new boolean[]{false, true}) {
            final var a = distortion(kind, 0, inverse);
            final var b = distortion(kind, 1, inverse);
            final var result = distortion(kind, 2, inverse);
            final var stateA = state(a);
            final var stateB = state(b);

            GeometryInterpolator.interpolate(a, b, 0.0, result);
            assertArrayEquals(stateA, state(result));
            GeometryInterpolator.interpolate(a, b, 1.0, result);
            assertArrayEquals(stateB, state(result));
            GeometryInterpolator.interpolate(a, b, HALF, result);
            assertArrayEquals(middle(stateA, stateB), state(result), ERROR);

            assertArrayEquals(stateA, state(a));
            assertArrayEquals(stateB, state(b));
        }
    }

    /**
     * The result can be one of the arguments.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenDistortionResultIsAnArgument_givesMiddle(final DistortionKind kind) {
        for (final var inverse : new boolean[]{false, true}) {
            final var expected = middle(state(distortion(kind, 0, inverse)), state(distortion(kind, 1, inverse)));

            final var a = distortion(kind, 0, inverse);
            final var b = distortion(kind, 1, inverse);
            GeometryInterpolator.interpolate(a, b, HALF, a);
            assertArrayEquals(expected, state(a), ERROR);
            assertArrayEquals(state(distortion(kind, 1, inverse)), state(b));

            final var other = distortion(kind, 0, inverse);
            GeometryInterpolator.interpolate(other, b, HALF, b);
            assertArrayEquals(expected, state(b), ERROR);
            assertArrayEquals(state(distortion(kind, 0, inverse)), state(other));
        }
    }

    /**
     * An inverse result wrapping the instance that an argument wraps receives its own copy, so that the argument is
     * not modified.
     */
    @Test
    void interpolate_whenInverseResultSharesWrappedDistortion_doesNotModifyArgument() {
        final var wrappedA = new DivisionDistortion(-0.1);
        final var wrappedB = new DivisionDistortion(-0.3);
        final var a = new InverseDistortion(new InverseDistortion(wrappedA));
        final var b = new InverseDistortion(new InverseDistortion(wrappedB));

        for (final var shared : List.of(wrappedA, wrappedB)) {
            final var result = new InverseDistortion(new InverseDistortion(shared));

            GeometryInterpolator.interpolate((Distortion) a, b, HALF, result);

            assertEquals(-0.1, wrappedA.getLambda());
            assertEquals(-0.3, wrappedB.getLambda());
            assertArrayEquals(new double[]{-0.2}, result.getParameters(), ERROR);
        }

        // the result is the first argument, and it shares its wrapped distortion with the second one
        final var first = new InverseDistortion(wrappedB);
        final var second = new InverseDistortion(wrappedB);
        final var third = new InverseDistortion(wrappedA);
        GeometryInterpolator.interpolate(third, second, HALF, third);
        assertSame(wrappedA, third.getDistortion());

        GeometryInterpolator.interpolate(first, second, HALF, first);
        assertNotSame(wrappedB, first.getDistortion());
        assertSame(wrappedB, second.getDistortion());
        assertEquals(-0.3, wrappedB.getLambda());
    }

    /**
     * A radial result keeps a null center only when it was null and the interpolated one is the origin, and points
     * of other objects are not written.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenRadialCentersAreNull_treatsThemAsOrigin() throws Exception {
        final var a = new RadialDistortion(0.1, 0.2);
        final var b = new RadialDistortion(0.3, 0.4);
        final var result = new RadialDistortion(0.0, 0.0);

        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertNull(result.getCenter());

        final var center = new InhomogeneousPoint2D(4.0, 6.0);
        b.setCenter(center);
        result.setCenter(center);
        GeometryInterpolator.interpolate(a, b, HALF, result);
        assertNotSame(center, result.getCenter());
        assertEquals(2.0, result.getCenter().getInhomX(), ERROR);
        assertEquals(3.0, result.getCenter().getInhomY(), ERROR);
        assertEquals(4.0, center.getInhomX());
        assertEquals(6.0, center.getInhomY());
        assertNull(a.getCenter());

        GeometryInterpolator.interpolate(a, a, HALF, result);
        assertEquals(0.0, result.getCenter().getInhomX());
        assertEquals(0.0, result.getCenter().getInhomY());
    }

    /**
     * Radial values that are not finite, and interpolated intrinsic parameters that cannot be inverted, are rejected
     * without modifying the result.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenRadialValuesAreInvalid_throwsIllegalArgumentException() throws Exception {
        final var valid = new RadialDistortion(new double[]{0.1, 0.2}, null, 1.0, 1.0, 0.0);
        final var negative = new RadialDistortion(new double[]{0.1, 0.2}, null, -1.0, 1.0, 0.0);
        final var nanParameters = new RadialDistortion(new double[]{Double.NaN, 0.2});
        final var infiniteCenter = new RadialDistortion(0.1, 0.2);
        final var center = new InhomogeneousPoint2D(1.0, 2.0);
        infiniteCenter.setCenter(center);
        center.setInhomogeneousCoordinates(Double.POSITIVE_INFINITY, 2.0);
        final var result = new RadialDistortion(new double[]{0.5, 0.6}, null, 3.0, 4.0, 0.5);
        final var expected = state(result);

        for (final var invalid : List.of(negative, nanParameters, infiniteCenter)) {
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));
            assertArrayEquals(expected, state(result));
        }
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(nanParameters, valid, 1.0, result));
        assertArrayEquals(expected, state(result));
        assertNull(result.getCenter());
    }

    /**
     * Distortions of another class, kind or number of parameters, and inverse mixed with non-inverse ones, are
     * rejected, as well as null arguments and invalid factors, without modifying the result.
     */
    @Test
    void interpolate_whenDistortionsDoNotMatch_throwsIllegalArgumentException() {
        final Distortion division = new DivisionDistortion(-0.1);
        final Distortion fieldOfView = new FieldOfViewDistortion(0.5);
        final Distortion inverse = new InverseDistortion(new DivisionDistortion(-0.1));
        final Distortion inverseFieldOfView = new InverseDistortion(new FieldOfViewDistortion(0.5));
        final Distortion twiceInverse = new InverseDistortion(new InverseDistortion(new DivisionDistortion(-0.1)));
        final Distortion radial = new RadialDistortion(0.1, 0.2);
        final Distortion longRadial = new RadialDistortion(new double[]{0.1, 0.2, 0.3});

        final var mismatched = List.of(
                List.of(fieldOfView, division, division),
                List.of(division, fieldOfView, division),
                List.of(division, division, fieldOfView),
                List.of(inverse, division, division),
                List.of(division, division, inverse),
                List.of(inverse, inverseFieldOfView, inverse),
                List.of(inverse, inverse, inverseFieldOfView),
                List.of(twiceInverse, inverse, inverse),
                List.of(inverse, inverse, twiceInverse),
                List.of(twiceInverse, twiceInverse, inverse),
                List.of(radial, longRadial, radial),
                List.of(radial, radial, longRadial));
        for (final var values : mismatched) {
            final var result = values.get(2);
            final var expected = state(result);
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(values.get(0), values.get(1), HALF, result));
            assertArrayEquals(expected, state(result));
        }

        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(null, division, HALF, division));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(division, null, HALF, division));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(division, division, HALF, (Distortion) null));
        for (final var t : new double[]{-0.1, 1.1, Double.NaN}) {
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(division, division, t, division));
        }
    }

    /**
     * Distorted cameras interpolate their cameras and distortions, without modifying the arguments.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenDistortedCameras_givesEndsAndMiddle(final DistortionKind kind) {
        final var a = distortedCamera(kind, 0);
        final var b = distortedCamera(kind, 1);
        final var result = new DistortedPinholeCamera(new PinholeCamera(), distortion(kind, 2, false));
        final var camera = result.getCamera();
        final var distortion = result.getDistortion();
        final var stateA = state(a);
        final var stateB = state(b);

        for (final var t : new double[]{0.0, HALF, 1.0}) {
            GeometryInterpolator.interpolate(a, b, t, result);
            assertInterpolated(a, b, t, result);
        }

        assertSame(camera, result.getCamera());
        assertSame(distortion, result.getDistortion());
        assertArrayEquals(stateA, state(a));
        assertArrayEquals(stateB, state(b));
    }

    /**
     * The result can be one of the arguments.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenDistortedCameraResultIsAnArgument_givesMiddle(final DistortionKind kind) {
        final var a = distortedCamera(kind, 0);
        final var b = distortedCamera(kind, 1);

        final var first = distortedCamera(kind, 0);
        GeometryInterpolator.interpolate(first, b, HALF, first);
        assertInterpolated(a, b, HALF, first);

        final var second = distortedCamera(kind, 1);
        GeometryInterpolator.interpolate(a, second, HALF, second);
        assertInterpolated(a, b, HALF, second);

        assertArrayEquals(state(distortedCamera(kind, 0)), state(a));
        assertArrayEquals(state(distortedCamera(kind, 1)), state(b));
    }

    /**
     * A camera or a distortion instance shared by the result and an argument is not modified: the result receives
     * its own instance.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(DistortionKind.class)
    void interpolate_whenResultSharesInstancesWithArgument_doesNotModifyArgument(final DistortionKind kind) {
        final var a = distortedCamera(kind, 0);
        final var b = distortedCamera(kind, 1);
        final var stateA = state(a);
        final var stateB = state(b);

        for (final var shared : List.of(a, b)) {
            final var result = new DistortedPinholeCamera(shared.getCamera(), shared.getDistortion());

            GeometryInterpolator.interpolate(a, b, HALF, result);

            assertNotSame(shared.getCamera(), result.getCamera());
            assertNotSame(shared.getDistortion(), result.getDistortion());
            assertInterpolated(a, b, HALF, result);
            assertArrayEquals(stateA, state(a));
            assertArrayEquals(stateB, state(b));
        }

        // the result is an argument, and it shares both instances with the other one
        final var other = new DistortedPinholeCamera(a.getCamera(), a.getDistortion());
        final var result = new DistortedPinholeCamera(a.getCamera(), a.getDistortion());
        GeometryInterpolator.interpolate(result, other, HALF, result);
        assertNotSame(other.getCamera(), result.getCamera());
        assertNotSame(other.getDistortion(), result.getDistortion());
        assertArrayEquals(stateA, state(other));
    }

    /**
     * Nothing is written when either the cameras or the distortions cannot be interpolated.
     *
     * @throws Exception never expected.
     */
    @Test
    void interpolate_whenDistortedCameraIsInvalid_throwsIllegalArgumentException() throws Exception {
        final var valid = distortedCamera(DistortionKind.DIVISION_DISTORTION, 0);
        final var invalidCamera = new DistortedPinholeCamera(new PinholeCamera(new Matrix(3, 4)),
                new DivisionDistortion(-0.2));
        final var invalidDistortion = new DistortedPinholeCamera(camera(1), new FieldOfViewDistortion(0.5));
        final var radial = new DistortedPinholeCamera(camera(0),
                new RadialDistortion(new double[]{0.1}, null, 1.0, 1.0, 0.0));
        final var negativeRadial = new DistortedPinholeCamera(camera(1),
                new RadialDistortion(new double[]{0.1}, null, -1.0, 1.0, 0.0));
        final var result = distortedCamera(DistortionKind.DIVISION_DISTORTION, 2);
        final var shared = new DistortedPinholeCamera(valid.getCamera(), valid.getDistortion());
        final var radialResult = new DistortedPinholeCamera(camera(2), new RadialDistortion(new double[]{0.7}));
        final var expected = state(result);
        final var expectedRadial = state(radialResult);
        final var camera = shared.getCamera();
        final var distortion = shared.getDistortion();

        for (final var invalid : List.of(invalidCamera, invalidDistortion)) {
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(valid, invalid, HALF, result));
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(invalid, valid, HALF, result));
            assertThrows(IllegalArgumentException.class,
                    () -> GeometryInterpolator.interpolate(valid, invalid, HALF, shared));
        }
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(radial, negativeRadial, HALF, radialResult));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(null, valid, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, null, HALF, result));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, valid, HALF, (DistortedPinholeCamera) null));
        assertThrows(IllegalArgumentException.class,
                () -> GeometryInterpolator.interpolate(valid, valid, Double.NaN, result));

        assertArrayEquals(expected, state(result));
        assertArrayEquals(expectedRadial, state(radialResult));
        assertSame(camera, shared.getCamera());
        assertSame(distortion, shared.getDistortion());
    }

    /**
     * Repeated interpolation of normalised distortions and of distorted cameras creates no objects.
     *
     * @param kind kind of distortion.
     */
    @ParameterizedTest
    @EnumSource(value = DistortionKind.class, mode = EnumSource.Mode.EXCLUDE, names = "BROWN_RADIAL_DISTORTION")
    void interpolate_whenDistortionsRepeated_allocatesNoMemory(final DistortionKind kind) {
        for (final var inverse : new boolean[]{false, true}) {
            final var a = distortion(kind, 0, inverse);
            final var b = distortion(kind, 1, inverse);
            final var result = distortion(kind, 2, inverse);

            assertNoAllocations(() -> GeometryInterpolator.interpolate(a, b, HALF, result));
        }

        final var a = distortedCamera(kind, 0);
        final var b = distortedCamera(kind, 1);
        final var result = distortedCamera(kind, 2);
        assertNoAllocations(() -> GeometryInterpolator.interpolate(a, b, HALF, result));
    }

    /**
     * Components are the parameters, followed for radial distortions by center, focal lengths and skew, and for
     * distorted cameras preceded by the components of the camera.
     *
     * @throws Exception never expected.
     */
    @Test
    void getNumberOfComponents_whenDistortionTypes_countsTheirValues() throws Exception {
        final var radial = new RadialDistortion(new double[]{0.1, 0.2}, new InhomogeneousPoint2D(3.0, 4.0), 5.0,
                6.0, 7.0);
        final var radialType = KeyframeType.distortion(radial);
        final var components = new double[radialType.getNumberOfComponents()];
        radialType.read(radial, components, 0);

        assertArrayEquals(new double[]{0.1, 0.2, 3.0, 4.0, 5.0, 6.0, 7.0}, components);
        assertEquals(-1, radialType.getRotationPosition());

        final var cameraType = KeyframeType.distortedPinholeCamera(radial);
        assertEquals(19, cameraType.getNumberOfComponents());
        assertEquals(3, cameraType.getRotationPosition());

        final var value = new DistortedPinholeCamera(camera(0), radial);
        final var all = new double[19];
        cameraType.read(value, all, 0);
        final var cameraComponents = new double[12];
        KeyframeType.PINHOLE_CAMERA.read(value.getCamera(), cameraComponents, 0);
        assertArrayEquals(cameraComponents, Arrays.copyOf(all, 12));
        assertArrayEquals(components, Arrays.copyOfRange(all, 12, 19));
    }

    /**
     * The template of a type is only used to create it, and values of other models are rejected.
     */
    @Test
    void distortion_whenValuesHaveAnotherModel_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> KeyframeType.distortion(null));
        assertThrows(IllegalArgumentException.class, () -> KeyframeType.distortedPinholeCamera(null));

        final var template = new RadialDistortion(0.1, 0.2);
        final var type = KeyframeType.distortion(template);
        template.setKParams(new double[]{1.0});
        assertEquals(7, type.getNumberOfComponents());

        final var times = new double[]{0.0};
        final var valid = new RadialDistortion(0.1, 0.2);
        final var shorter = new RadialDistortion(new double[]{0.1});
        final var inverse = new InverseDistortion(new RadialDistortion(0.1, 0.2));
        for (final var invalid : new Distortion[]{shorter, inverse, new DivisionDistortion(0.1), null}) {
            assertThrows(IllegalArgumentException.class,
                    () -> KeyframeTrack.linear(type, times, Arrays.asList(invalid)));
        }
        final var evaluator = KeyframeTrack.linear(type, times, List.<Distortion>of(valid)).createEvaluator();
        final var other = new DivisionDistortion(0.7);
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, shorter));
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, inverse));
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, other));
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, null));
        assertEquals(0.7, other.getLambda());
        assertArrayEquals(new double[]{0.1}, shorter.getParameters());

        final var inverseType = KeyframeType.distortion(inverse);
        assertThrows(IllegalArgumentException.class,
                () -> KeyframeTrack.step(inverseType, times, List.<Distortion>of(valid)));
        assertThrows(IllegalArgumentException.class, () -> KeyframeTrack.step(inverseType, times,
                List.<Distortion>of(new InverseDistortion(new DivisionDistortion(0.1)))));

        final var cameraType = KeyframeType.distortedPinholeCamera(valid);
        final var cameraEvaluator = KeyframeTrack.linear(cameraType, times,
                List.of(new DistortedPinholeCamera(camera(0), valid))).createEvaluator();
        final var result = new DistortedPinholeCamera(new PinholeCamera(), new DivisionDistortion(0.7));
        final var matrix = result.getCamera().getInternalMatrix();
        assertThrows(IllegalArgumentException.class, () -> cameraEvaluator.evaluate(0.0, result));
        assertThrows(IllegalArgumentException.class, () -> cameraEvaluator.evaluate(0.0, null));
        assertArrayEquals(matrix.getBuffer(), result.getCamera().getInternalMatrix().getBuffer());
    }

    /**
     * Keyframes whose components are not valid for the model, or are not finite, are rejected when the track is
     * created.
     */
    @Test
    void distortion_whenKeyframeIsOutOfTheModelRange_throwsIllegalArgumentException() {
        final var times = new double[]{0.0};
        final var fieldOfView = KeyframeType.distortion(new FieldOfViewDistortion(0.5));
        assertThrows(IllegalArgumentException.class,
                () -> KeyframeTrack.linear(fieldOfView, times, new double[]{4.0}));

        final var radial = KeyframeType.distortion(new InverseDistortion(new RadialDistortion(new double[]{0.1})));
        // the horizontal focal length is zero
        assertThrows(IllegalArgumentException.class,
                () -> KeyframeTrack.linear(radial, times, new double[]{0.1, 0.0, 0.0, 0.0, 1.0, 0.0}));
        assertThrows(IllegalArgumentException.class,
                () -> KeyframeTrack.linear(radial, times, new double[]{Double.NaN, 0.0, 0.0, 1.0, 1.0, 0.0}));

        final var camera = KeyframeType.distortedPinholeCamera(new FieldOfViewDistortion(0.5));
        final var values = new double[13];
        camera.read(new DistortedPinholeCamera(camera(0), new FieldOfViewDistortion(0.5)), values, 0);
        values[12] = -1.0;
        assertThrows(IllegalArgumentException.class, () -> KeyframeTrack.step(camera, times, values));
    }

    /**
     * A cubic curve going out of the range of the model makes the evaluation fail, without modifying the result.
     */
    @Test
    void evaluate_whenCubicCurveLeavesTheModelRange_throwsIllegalArgumentException() {
        final var times = new double[]{0.0, 1.0};
        final var type = KeyframeType.distortion(new FieldOfViewDistortion(0.1));
        final var track = KeyframeTrack.hermite(type, times, new double[]{0.1, 0.1}, new double[2],
                new double[]{-10.0, 0.0});
        final var result = new FieldOfViewDistortion(0.3);

        assertThrows(IllegalArgumentException.class, () -> track.createEvaluator().evaluate(HALF, result));
        assertEquals(0.3, result.getOmega());

        final var cameraType = KeyframeType.distortedPinholeCamera(new FieldOfViewDistortion(0.1));
        final var values = new double[26];
        cameraType.read(new DistortedPinholeCamera(camera(0), new FieldOfViewDistortion(0.1)), values, 0);
        cameraType.read(new DistortedPinholeCamera(camera(1), new FieldOfViewDistortion(0.1)), values, 13);
        final var outTangents = new double[26];
        outTangents[12] = -10.0;
        final var cameraTrack = KeyframeTrack.hermite(cameraType, times, values, new double[26], outTangents);
        final var cameraResult = distortedCamera(DistortionKind.FIELD_OF_VIEW_DISTORTION, 2);
        final var expected = state(cameraResult);

        assertThrows(IllegalArgumentException.class,
                () -> cameraTrack.createEvaluator().evaluate(HALF, cameraResult));
        assertArrayEquals(expected, state(cameraResult));
    }

    /**
     * A distorted camera whose rotation keyframes are a quaternion and its negation does not turn, in any mode.
     *
     * @param sign sign of the second rotation.
     * @throws Exception never expected.
     */
    @ParameterizedTest
    @ValueSource(doubles = {1.0, -1.0})
    void evaluate_whenDistortedCameraRotationIsNegated_doesNotTurn(final double sign) throws Exception {
        final var type = KeyframeType.distortedPinholeCamera(new DivisionDistortion(-0.1));
        final var values = new double[26];
        final var keyframe = distortedCamera(DistortionKind.DIVISION_DISTORTION, 0);
        type.read(keyframe, values, 0);
        type.read(keyframe, values, 13);
        for (var i = 16; i < 20; i++) {
            values[i] *= sign;
        }
        final var times = new double[]{0.0, 1.0};
        final var zero = new double[26];
        final var controlTimes = new double[]{0.3};
        final var tracks = List.of(
                KeyframeTrack.step(type, times, values),
                KeyframeTrack.linear(type, times, values),
                KeyframeTrack.hermite(type, times, values, zero, zero),
                KeyframeTrack.bezier(type, times, values, controlTimes, Arrays.copyOf(values, 13), controlTimes,
                        Arrays.copyOfRange(values, 13, 26)));
        final var expected = (Quaternion) keyframe.getCamera().getCameraRotation();

        for (final var track : tracks) {
            final var evaluator = track.createEvaluator();
            final var result = distortedCamera(DistortionKind.DIVISION_DISTORTION, 2);
            for (final var time : new double[]{0.0, 0.25, HALF, 0.75, 1.0}) {
                evaluator.evaluate(time, result);
                final var rotation = (Quaternion) result.getCamera().getCameraRotation();
                assertArrayEquals(expected.getValues(), rotation.getValues(), ERROR);
            }
        }
    }

    /**
     * Creates a distortion.
     *
     * @param kind    kind of distortion.
     * @param index   value changing its parameters.
     * @param inverse true to wrap it into an inverse distortion.
     * @return the distortion.
     */
    private static Distortion distortion(final DistortionKind kind, final int index, final boolean inverse) {
        final var length = kind == DistortionKind.BROWN_RADIAL_DISTORTION ? 2 : kind.getNumParameters();
        final var parameters = new double[length];
        for (var i = 0; i < length; i++) {
            parameters[i] = 0.3 + 0.2 * index + 0.01 * i;
        }
        final var result = Distortion.create(kind, parameters);
        if (result instanceof RadialDistortion radial) {
            try {
                radial.setIntrinsic(new InhomogeneousPoint2D(1.0 + index, 2.0 - index), 10.0 + index,
                        11.0 - index, 0.1 * index);
            } catch (final Exception e) {
                throw new IllegalStateException(e);
            }
        }
        return inverse ? new InverseDistortion(result) : result;
    }

    /**
     * Creates a decomposed camera with a quaternion rotation.
     *
     * @param index value changing its parameters.
     * @return the camera.
     */
    private static PinholeCamera camera(final int index) {
        return new PinholeCamera(
                new PinholeCameraIntrinsicParameters(100.0 + 10.0 * index, 110.0, 10.0 + index, 20.0, 0.1),
                new Quaternion(new double[]{0.0, 0.6, 0.8}, 0.3 + 0.4 * index),
                new InhomogeneousPoint3D(index, 2.0, -3.0));
    }

    /**
     * Creates a distorted camera.
     *
     * @param kind  kind of distortion.
     * @param index value changing its parameters.
     * @return the distorted camera.
     */
    private static DistortedPinholeCamera distortedCamera(final DistortionKind kind, final int index) {
        return new DistortedPinholeCamera(camera(index), distortion(kind, index, false));
    }

    /**
     * Gets the whole state of a distortion.
     *
     * @param value distortion.
     * @return its parameters, followed by the intrinsic parameters of a radial one.
     */
    private static double[] state(final Distortion value) {
        var inner = value;
        while (inner instanceof InverseDistortion inverse) {
            inner = inverse.getDistortion();
        }
        final var parameters = inner.getParameters();
        if (inner instanceof RadialDistortion radial) {
            final var result = Arrays.copyOf(parameters, parameters.length + 5);
            final var center = radial.getCenter();
            result[parameters.length] = center != null ? center.getInhomX() : 0.0;
            result[parameters.length + 1] = center != null ? center.getInhomY() : 0.0;
            result[parameters.length + 2] = radial.getHorizontalFocalLength();
            result[parameters.length + 3] = radial.getVerticalFocalLength();
            result[parameters.length + 4] = radial.getSkew();
            return result;
        }
        return parameters;
    }

    /**
     * Gets the state of a distorted camera.
     *
     * @param value distorted camera.
     * @return the camera matrix followed by the state of the distortion.
     */
    private static double[] state(final DistortedPinholeCamera value) {
        final var matrix = value.getCamera().getInternalMatrix().getBuffer();
        final var distortion = state(value.getDistortion());
        final var result = Arrays.copyOf(matrix, matrix.length + distortion.length);
        System.arraycopy(distortion, 0, result, matrix.length, distortion.length);
        return result;
    }

    /**
     * Computes the mean of two states.
     *
     * @param a first state.
     * @param b second state.
     * @return the mean.
     */
    private static double[] middle(final double[] a, final double[] b) {
        final var result = new double[a.length];
        for (var i = 0; i < a.length; i++) {
            result[i] = HALF * (a[i] + b[i]);
        }
        return result;
    }

    /**
     * Asserts that a distorted camera is the interpolation of two others.
     *
     * @param a      first distorted camera.
     * @param b      second distorted camera.
     * @param t      interpolation factor.
     * @param result distorted camera to be checked.
     */
    private static void assertInterpolated(final DistortedPinholeCamera a, final DistortedPinholeCamera b,
                                           final double t, final DistortedPinholeCamera result) {
        final var camera = new PinholeCamera();
        GeometryInterpolator.interpolate(a.getCamera(), b.getCamera(), t, camera);
        assertArrayEquals(camera.getInternalMatrix().getBuffer(),
                result.getCamera().getInternalMatrix().getBuffer(), CAMERA_ERROR);

        final var first = state(a.getDistortion());
        final var second = state(b.getDistortion());
        final var expected = new double[first.length];
        for (var i = 0; i < expected.length; i++) {
            expected[i] = (1.0 - t) * first[i] + t * second[i];
        }
        assertArrayEquals(expected, state(result.getDistortion()), ERROR);
    }

    /**
     * Asserts that an action allocates no memory once it has been run repeatedly.
     *
     * @param action action to be run.
     */
    private static void assertNoAllocations(final Runnable action) {
        final var bean = allocationBean();
        for (var i = 0; i < 20_000; i++) {
            action.run();
        }
        final var before = bean.getCurrentThreadAllocatedBytes();
        for (var i = 0; i < 10_000; i++) {
            action.run();
        }
        final var allocated = bean.getCurrentThreadAllocatedBytes() - before;

        // less than one byte per call, to ignore unrelated allocations of the JVM
        assertTrue(allocated < 10_000, "allocated bytes: " + allocated);
    }

    /**
     * Gets the bean measuring allocated memory, skipping the test if it is not supported.
     *
     * @return the bean.
     */
    private static ThreadMXBean allocationBean() {
        final var bean = ManagementFactory.getThreadMXBean();
        assumeTrue(bean instanceof ThreadMXBean);
        final var result = (ThreadMXBean) bean;
        assumeTrue(result.isThreadAllocatedMemorySupported() && result.isThreadAllocatedMemoryEnabled());
        return result;
    }
}
