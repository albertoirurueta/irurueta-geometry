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

import com.irurueta.geometry.distortion.BrownConradyDistortion;
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.Distortion;
import com.irurueta.geometry.distortion.DistortionKind;
import com.irurueta.geometry.distortion.DivisionDistortion;
import com.irurueta.geometry.distortion.FieldOfViewDistortion;
import com.irurueta.geometry.distortion.InverseDistortion;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.numerical.interpolation.SlerpKeyframeInterpolator;
import com.sun.management.ThreadMXBean;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.concurrent.Callable;
import java.util.concurrent.Executors;
import java.util.function.Function;
import java.util.function.Supplier;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Tests for {@link KeyframeTrack}.
 */
class KeyframeTrackTest {

    /**
     * Tolerance for computed values.
     */
    private static final double ERROR = 1e-9;

    /**
     * Tolerance for values computed with float precision.
     */
    private static final double FLOAT_ERROR = 1e-5;

    /**
     * Tolerance for values of cameras, which are decomposed from their matrices.
     */
    private static final double CAMERA_ERROR = 1e-7;

    /**
     * Tolerance for rotations that must not turn.
     */
    private static final double ROTATION_ERROR = 1e-12;

    /**
     * Angle turned between two very close rotations.
     */
    private static final double CLOSE_ANGLE = 1e-6;

    /**
     * Rotation angles of consecutive keyframes, the last two of them being very close.
     */
    private static final double[] CLOSE_ANGLES = {0.2, 1.5, 1.5 + CLOSE_ANGLE};

    /**
     * Time halfway between two keyframes at times zero and one.
     */
    private static final double HALF = 0.5;

    /**
     * Times of the keyframes.
     */
    private static final double[] TIMES = {1.0, 2.5, 3.0};

    /**
     * Number of keyframes.
     */
    private static final int KEYFRAMES = 3;

    /**
     * Fractions of each segment, or Bezier parameters, being evaluated.
     */
    private static final double[] FRACTIONS = {0.1, 0.5, 0.85};

    /**
     * Times outside the keyframes, on each side.
     */
    private static final double[] BEFORE = {0.5, -100.0, Double.NEGATIVE_INFINITY};

    /**
     * Times after the keyframes.
     */
    private static final double[] AFTER = {3.5, 100.0, Double.POSITIVE_INFINITY};

    /**
     * Fraction of a segment where the time of the start control point is.
     */
    private static final double START_CONTROL = 0.2;

    /**
     * Fraction of a segment where the time of the end control point is.
     */
    private static final double END_CONTROL = 0.7;

    /**
     * Calls run before measuring allocations.
     */
    private static final int WARM_UP_CALLS = 20_000;

    /**
     * Calls whose allocations are measured.
     */
    private static final int MEASURED_CALLS = 10_000;

    /**
     * Number of threads evaluating a track at the same time.
     */
    private static final int THREADS = 8;

    /**
     * Number of times evaluated by each thread or order.
     */
    private static final int SAMPLES = 200;

    /**
     * Seed of random times.
     */
    private static final long SEED = 153L;

    /**
     * Value used to overwrite the arrays returned by a track.
     */
    private static final double OVERWRITTEN_VALUE = 100.0;

    /**
     * At each keyframe, every mode gives the value of the keyframe, and before the first or after the last one the
     * value of that keyframe is held, also at infinite times.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenTimeIsAKeyframeOrOutOfRange_givesKeyframeValue(final Fixture<T> fixture) {
        final var values = aligned(fixture);
        for (final var mode : KeyframeTrackMode.values()) {
            final var track = track(mode, fixture);
            final var evaluator = track.createEvaluator();
            final var result = fixture.results().get();

            for (var k = 0; k < KEYFRAMES; k++) {
                evaluator.evaluate(TIMES[k], result);
                assertComponents(fixture, component(values, fixture, k), result);
            }
            for (final var time : BEFORE) {
                evaluator.evaluate(time, result);
                assertComponents(fixture, component(values, fixture, 0), result);
            }
            for (final var time : AFTER) {
                evaluator.evaluate(time, result);
                assertComponents(fixture, component(values, fixture, KEYFRAMES - 1), result);
            }

            assertSame(fixture.type(), track.getType());
            assertEquals(KEYFRAMES, track.getNumberOfKeyframes());
            assertEquals(TIMES[0], track.getFirstTime());
            assertEquals(TIMES[KEYFRAMES - 1], track.getLastTime());
        }
    }

    /**
     * A track with a single keyframe has its value at any time, in every mode.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenSingleKeyframe_givesItsValue(final Fixture<T> fixture) {
        final var type = fixture.type();
        final var times = new double[]{2.0};
        final var values = List.of(fixture.keyframes().getFirst());
        final var expected = components(type, values.getFirst());
        final var tangents = new double[type.getNumberOfComponents()];
        final var none = new double[0];
        final var tracks = List.of(
                KeyframeTrack.step(type, times, values),
                KeyframeTrack.linear(type, times, values),
                KeyframeTrack.hermite(type, times, values, tangents, tangents),
                KeyframeTrack.bezier(type, times, values, none, none, none, none));

        for (final var track : tracks) {
            final var evaluator = track.createEvaluator();
            final var result = fixture.results().get();
            for (final var time : new double[]{Double.NEGATIVE_INFINITY, 0.0, 2.0, 5.0, Double.POSITIVE_INFINITY}) {
                evaluator.evaluate(time, result);
                assertComponents(fixture, expected, result);
            }
        }
    }

    /**
     * A step track holds the value of the keyframe starting each segment.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenStepTrack_holdsPreviousKeyframe(final Fixture<T> fixture) {
        final var values = aligned(fixture);
        final var evaluator = track(KeyframeTrackMode.STEP, fixture).createEvaluator();
        final var result = fixture.results().get();

        for (var k = 0; k < KEYFRAMES - 1; k++) {
            for (final var fraction : FRACTIONS) {
                evaluator.evaluate(time(k, fraction), result);
                assertComponents(fixture, component(values, fixture, k), result);
            }
        }
    }

    /**
     * A linear track gives in each segment the same values as {@link GeometryInterpolator}.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenLinearTrack_givesInterpolationOfSegment(final Fixture<T> fixture) {
        final var evaluator = track(KeyframeTrackMode.LINEAR, fixture).createEvaluator();
        final var result = fixture.results().get();
        final var expected = fixture.results().get();

        for (var k = 0; k < KEYFRAMES - 1; k++) {
            for (final var fraction : FRACTIONS) {
                final var time = time(k, fraction);
                evaluator.evaluate(time, result);
                interpolate(fixture.keyframes().get(k), fixture.keyframes().get(k + 1),
                        (time - TIMES[k]) / (TIMES[k + 1] - TIMES[k]), expected);
                assertComponents(fixture, components(fixture.type(), expected), result);
            }
        }
    }

    /**
     * A Hermite track follows the cubic spline of glTF 2.0, with normalized rotations.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenHermiteTrack_followsGltfSpline(final Fixture<T> fixture) {
        final var components = fixture.type().getNumberOfComponents();
        final var values = aligned(fixture);
        final var inTangents = perturbation(KEYFRAMES * components, 1);
        final var outTangents = perturbation(KEYFRAMES * components, 2);
        final var evaluator = KeyframeTrack.hermite(fixture.type(), TIMES, values, inTangents, outTangents)
                .createEvaluator();
        final var result = fixture.results().get();
        final var expected = new double[components];

        for (var k = 0; k < KEYFRAMES - 1; k++) {
            final var length = TIMES[k + 1] - TIMES[k];
            for (final var s : FRACTIONS) {
                final var s2 = s * s;
                final var s3 = s2 * s;
                for (var c = 0; c < components; c++) {
                    final var i = k * components + c;
                    final var j = i + components;
                    expected[c] = (2.0 * s3 - 3.0 * s2 + 1.0) * values[i]
                            + length * (s3 - 2.0 * s2 + s) * outTangents[i]
                            + (-2.0 * s3 + 3.0 * s2) * values[j]
                            + length * (s3 - s2) * inTangents[j];
                }
                normalizeRotation(expected, fixture.type());

                evaluator.evaluate(time(k, s), result);

                assertComponents(fixture, expected, result);
            }
        }
    }

    /**
     * A B&eacute;zier track with control times shared by the components passes through the points of the curve.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenBezierTrackWithSharedTimes_followsCurve(final Fixture<T> fixture) {
        final var components = fixture.type().getNumberOfComponents();
        final var values = aligned(fixture);
        final var startValues = controlValues(values, components, 0, 3);
        final var endValues = controlValues(values, components, 1, 4);
        final var startTimes = new double[KEYFRAMES - 1];
        final var endTimes = new double[KEYFRAMES - 1];
        for (var k = 0; k < KEYFRAMES - 1; k++) {
            startTimes[k] = time(k, START_CONTROL);
            endTimes[k] = time(k, END_CONTROL);
        }
        final var evaluator = KeyframeTrack.bezier(fixture.type(), TIMES, values, startTimes, startValues, endTimes,
                endValues).createEvaluator();
        final var result = fixture.results().get();
        final var expected = new double[components];

        for (var k = 0; k < KEYFRAMES - 1; k++) {
            for (final var s : FRACTIONS) {
                for (var c = 0; c < components; c++) {
                    final var i = k * components + c;
                    expected[c] = bezier(s, values[i], startValues[i], endValues[i], values[i + components]);
                }
                normalizeRotation(expected, fixture.type());

                evaluator.evaluate(bezier(s, TIMES[k], startTimes[k], endTimes[k], TIMES[k + 1]), result);

                assertComponents(fixture, expected, result);
            }
        }
    }

    /**
     * A B&eacute;zier track with control times per component passes through the points of the curve of each
     * component. The four components of a rotation share their times, since they are normalized together.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenBezierTrackWithTimesPerComponent_followsCurves(final Fixture<T> fixture) {
        final var components = fixture.type().getNumberOfComponents();
        final var rotation = fixture.type().getRotationPosition();
        final var values = aligned(fixture);
        final var startValues = controlValues(values, components, 0, 3);
        final var endValues = controlValues(values, components, 1, 4);
        final var startTimes = new double[(KEYFRAMES - 1) * components];
        final var endTimes = new double[startTimes.length];
        for (var i = 0; i < startTimes.length; i++) {
            final var k = i / components;
            final var group = isRotation(rotation, i % components) ? rotation : i % components;
            startTimes[i] = time(k, START_CONTROL + 0.01 * group);
            endTimes[i] = time(k, END_CONTROL + 0.01 * group);
        }
        final var evaluator = KeyframeTrack.bezier(fixture.type(), TIMES, values, startTimes, startValues, endTimes,
                endValues).createEvaluator();
        final var result = fixture.results().get();

        for (var k = 0; k < KEYFRAMES - 1; k++) {
            for (var c = 0; c < components; c++) {
                for (final var s : FRACTIONS) {
                    final var index = k * components + c;
                    evaluator.evaluate(bezier(s, TIMES[k], startTimes[index], endTimes[index], TIMES[k + 1]),
                            result);
                    final var actual = components(fixture.type(), result);

                    if (isRotation(rotation, c)) {
                        final var expected = new double[components];
                        for (var j = rotation; j < rotation + Quaternion.N_PARAMS; j++) {
                            final var i = k * components + j;
                            expected[j] = bezier(s, values[i], startValues[i], endValues[i], values[i + components]);
                        }
                        normalizeRotation(expected, fixture.type());
                        assertRotation(expected, actual, rotation, fixture.tolerance());
                    } else {
                        assertEquals(bezier(s, values[index], startValues[index], endValues[index],
                                values[index + components]), actual[c], fixture.tolerance());
                    }
                }
            }
        }
    }

    /**
     * A quaternion followed by its negation does not turn, in every mode, with zero tangents and control points at
     * the keyframes.
     *
     * @param mode mode of the track.
     */
    @ParameterizedTest
    @EnumSource(KeyframeTrackMode.class)
    void evaluate_whenQuaternionIsFollowedByItsNegation_doesNotTurn(final KeyframeTrackMode mode) {
        final var q = quaternion(0.7);
        final var values = new double[2 * Quaternion.N_PARAMS];
        KeyframeType.QUATERNION.read(q, values, 0);
        for (var i = 0; i < Quaternion.N_PARAMS; i++) {
            values[Quaternion.N_PARAMS + i] = -values[i];
        }
        final var times = new double[]{0.0, 1.0};
        final var zero = new double[values.length];
        final var track = switch (mode) {
            case STEP -> KeyframeTrack.step(KeyframeType.QUATERNION, times, values);
            case LINEAR -> KeyframeTrack.linear(KeyframeType.QUATERNION, times, values);
            case HERMITE -> KeyframeTrack.hermite(KeyframeType.QUATERNION, times, values, zero, zero);
            case BEZIER -> KeyframeTrack.bezier(KeyframeType.QUATERNION, times, values, new double[]{0.3},
                    Arrays.copyOfRange(values, 0, Quaternion.N_PARAMS), new double[]{0.6},
                    Arrays.copyOfRange(values, Quaternion.N_PARAMS, values.length));
        };
        final var evaluator = track.createEvaluator();
        final var result = new Quaternion();

        for (var i = 0; i <= 10; i++) {
            evaluator.evaluate(i / 10.0, result);
            assertArrayEquals(q.getValues(), result.getValues(), ERROR);
        }
    }

    /**
     * A linear track of a type with a rotation gives the same results as a {@link SlerpKeyframeInterpolator} at the
     * keyframes, between them and out of range, and turns at constant speed between very close rotations.
     */
    @Test
    void evaluate_whenLinearTrackHasRotation_givesSameResultsAsSlerpInterpolator() {
        final var type = KeyframeType.METRIC_TRANSFORMATION_3D;
        final var components = type.getNumberOfComponents();
        final var position = type.getRotationPosition();
        final var values = new double[KEYFRAMES * components];
        for (var k = 0; k < KEYFRAMES; k++) {
            final var keyframe = new MetricTransformation3D(quaternion(CLOSE_ANGLES[k]),
                    new double[]{-k, 2.0 * k, 1.0}, 1.0 + k);
            type.read(keyframe, values, k * components);
        }
        final var evaluator = KeyframeTrack.linear(type, TIMES, values).createEvaluator();
        final var interpolator = new SlerpKeyframeInterpolator(TIMES, values, components, position);
        final var expected = new double[components];
        final var result = new MetricTransformation3D();

        final var times = new ArrayList<Double>();
        for (final var time : BEFORE) {
            times.add(time);
        }
        for (var k = 0; k < KEYFRAMES; k++) {
            times.add(TIMES[k]);
        }
        for (var segment = 0; segment < KEYFRAMES - 1; segment++) {
            for (final var fraction : FRACTIONS) {
                times.add(time(segment, fraction));
            }
        }
        for (final var time : AFTER) {
            times.add(time);
        }
        for (final var time : times) {
            evaluator.evaluate(time, result);
            interpolator.interpolate(time, 0, expected, 0);
            assertArrayEquals(expected, components(type, result), ROTATION_ERROR);
        }

        // angle turned from the keyframe starting the segment between very close rotations
        final var segment = KEYFRAMES - 2;
        final var start = segment * components + position;
        for (final var fraction : FRACTIONS) {
            evaluator.evaluate(time(segment, fraction), result);
            final var actual = components(type, result);
            var dot = 0.0;
            for (var i = 0; i < Quaternion.N_PARAMS; i++) {
                dot += values[start + i] * actual[position + i];
            }
            var sum = 0.0;
            for (var i = 0; i < Quaternion.N_PARAMS; i++) {
                final var orthogonal = actual[position + i] - dot * values[start + i];
                sum += orthogonal * orthogonal;
            }
            assertEquals(fraction * CLOSE_ANGLE, 2.0 * Math.atan2(Math.sqrt(sum), dot), ROTATION_ERROR);
        }
    }

    /**
     * Negating a keyframe together with its tangents and control points gives the same rotations.
     *
     * @param mode mode of the track.
     */
    @ParameterizedTest
    @EnumSource(KeyframeTrackMode.class)
    void evaluate_whenKeyframeAndItsTangentsAreNegated_givesSameRotations(final KeyframeTrackMode mode) {
        final var components = Quaternion.N_PARAMS;
        final var values = new double[KEYFRAMES * components];
        for (var k = 0; k < KEYFRAMES; k++) {
            KeyframeType.QUATERNION.read(quaternion(0.2 + 0.7 * k), values, k * components);
        }
        final var inTangents = perturbation(values.length, 1);
        final var outTangents = perturbation(values.length, 2);
        final var startValues = controlValues(values, components, 0, 3);
        final var endValues = controlValues(values, components, 1, 4);

        for (var negated = 0; negated < KEYFRAMES; negated++) {
            final var original = quaternionTrack(mode, values, inTangents, outTangents, startValues, endValues)
                    .createEvaluator();
            // the first keyframe gives the sign of the whole track, the other ones are aligned with it
            final var other = quaternionTrack(mode,
                    negate(values, negated * components), negate(inTangents, negated * components),
                    negate(outTangents, negated * components), negate(startValues, negated * components),
                    negate(endValues, (negated - 1) * components)).createEvaluator();
            final var expected = new Quaternion();
            final var result = new Quaternion();

            for (var i = 0; i <= SAMPLES; i++) {
                final var time = TIMES[0] + i * (TIMES[KEYFRAMES - 1] - TIMES[0]) / SAMPLES;
                original.evaluate(time, expected);
                other.evaluate(time, result);
                assertRotation(expected.getValues(), result.getValues(), 0, ERROR);
            }
        }
    }

    /**
     * A cubic curve whose rotation cannot be normalized gives the rotation of the keyframe starting the segment.
     *
     * @param tangent value of the outgoing tangent of the scalar part.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-4.0, Double.MAX_VALUE, -Double.MAX_VALUE})
    void evaluate_whenCubicRotationCannotBeNormalized_givesFirstKeyframe(final double tangent) {
        final var values = new double[]{1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0};
        final var inTangents = new double[]{0.0, 0.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0};
        final var outTangents = new double[]{tangent, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        final var evaluator = KeyframeTrack.hermite(KeyframeType.QUATERNION, new double[]{0.0, 1.0}, values,
                inTangents, outTangents).createEvaluator();
        final var result = new Quaternion();

        evaluator.evaluate(0.5, result);

        assertArrayEquals(new double[]{1.0, 0.0, 0.0, 0.0}, result.getValues(), ERROR);
    }

    /**
     * The segment remembered by an evaluator does not change its results, for increasing, decreasing and random
     * times.
     *
     * @param mode mode of the track.
     */
    @ParameterizedTest
    @EnumSource(KeyframeTrackMode.class)
    void evaluate_whenTimesAreInAnyOrder_givesSameResults(final KeyframeTrackMode mode) {
        final var fixture = fixture("metric", KeyframeType.METRIC_TRANSFORMATION_3D, metricTransformations(),
                MetricTransformation3D::new, ERROR);
        final var track = track(mode, fixture);
        final var random = new Random(SEED);
        final var increasing = sampleTimes();
        final var decreasing = new double[SAMPLES];
        final var shuffled = new double[SAMPLES];
        for (var i = 0; i < SAMPLES; i++) {
            decreasing[i] = increasing[SAMPLES - 1 - i];
            shuffled[i] = increasing[random.nextInt(SAMPLES)];
        }

        for (final var times : List.of(increasing, decreasing, shuffled)) {
            final var evaluator = track.createEvaluator();
            final var result = fixture.results().get();
            final var expected = fixture.results().get();
            for (final var time : times) {
                evaluator.evaluate(time, result);
                track.createEvaluator().evaluate(time, expected);
                assertArrayEquals(components(fixture.type(), expected), components(fixture.type(), result));
            }
        }
    }

    /**
     * Changing the lists, values and arrays used to create a track has no effect.
     *
     * @param mode mode of the track.
     */
    @ParameterizedTest
    @EnumSource(KeyframeTrackMode.class)
    void evaluate_whenSourcesAreModifiedAfterCreation_givesSameResults(final KeyframeTrackMode mode) {
        final var type = KeyframeType.POINT_3D;
        final var points = new ArrayList<Point3D>();
        for (var k = 0; k < KEYFRAMES; k++) {
            points.add(new InhomogeneousPoint3D(k, 2.0 * k, 3.0 * k));
        }
        final var times = TIMES.clone();
        final var packed = new double[KEYFRAMES * 3];
        for (var k = 0; k < KEYFRAMES; k++) {
            type.read(points.get(k), packed, k * 3);
        }
        final var tangents = perturbation(packed.length, 1);
        final var startTimes = new double[]{time(0, START_CONTROL), time(1, START_CONTROL)};
        final var endTimes = new double[]{time(0, END_CONTROL), time(1, END_CONTROL)};
        final var control = perturbation((KEYFRAMES - 1) * 3, 2);
        final var tracks = switch (mode) {
            case STEP -> List.of(KeyframeTrack.step(type, times, points), KeyframeTrack.step(type, times, packed));
            case LINEAR -> List.of(KeyframeTrack.linear(type, times, points),
                    KeyframeTrack.linear(type, times, packed));
            case HERMITE -> List.of(KeyframeTrack.hermite(type, times, points, tangents, tangents),
                    KeyframeTrack.hermite(type, times, packed, tangents, tangents));
            case BEZIER -> List.of(
                    KeyframeTrack.bezier(type, times, points, startTimes, control, endTimes, control),
                    KeyframeTrack.bezier(type, times, packed, startTimes, control, endTimes, control));
        };
        final var result = new InhomogeneousPoint3D();
        final var expected = new ArrayList<double[]>();
        for (final var track : tracks) {
            for (final var time : sampleTimes()) {
                track.createEvaluator().evaluate(time, result);
                expected.add(components(type, result));
            }
        }

        points.getFirst().setInhomogeneousCoordinates(100.0, 100.0, 100.0);
        points.clear();
        for (final var array : new double[][]{times, packed, tangents, startTimes, endTimes, control}) {
            Arrays.fill(array, 100.0);
        }

        var index = 0;
        for (final var track : tracks) {
            for (final var time : sampleTimes()) {
                track.createEvaluator().evaluate(time, result);
                assertArrayEquals(expected.get(index++), components(type, result));
            }
        }
    }

    /**
     * Creating and evaluating tracks does not modify the keyframes, bit for bit.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenTrackIsCreatedAndEvaluated_leavesKeyframesUnchanged(final Fixture<T> fixture) {
        final var before = new ArrayList<double[]>();
        for (final var keyframe : fixture.keyframes()) {
            before.add(fixture.state().apply(keyframe));
        }

        for (final var mode : KeyframeTrackMode.values()) {
            final var evaluator = track(mode, fixture).createEvaluator();
            final var result = fixture.results().get();
            for (final var time : sampleTimes()) {
                evaluator.evaluate(time, result);
            }
        }

        for (var k = 0; k < KEYFRAMES; k++) {
            assertArrayEquals(before.get(k), fixture.state().apply(fixture.keyframes().get(k)));
        }
    }

    /**
     * Repeated evaluations allocate no memory.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenRepeated_allocatesNoMemory(final Fixture<T> fixture) {
        // radial distortions create objects whenever their intrinsic parameters are set
        assumeTrue(!fixture.name().toLowerCase(Locale.ROOT).contains("radial"));
        final var times = sampleTimes();

        for (final var mode : KeyframeTrackMode.values()) {
            final var evaluator = track(mode, fixture).createEvaluator();
            final var result = fixture.results().get();
            final var counter = new int[1];

            assertNoAllocations(() -> evaluator.evaluate(times[counter[0]++ % times.length], result));
        }
    }

    /**
     * Several threads, each one with its own evaluator and result, get the same values as a single thread, bit for
     * bit.
     *
     * @param fixture values of a type.
     * @param <T>     type of the values.
     * @throws Exception never expected.
     */
    @ParameterizedTest
    @MethodSource("fixtures")
    <T> void evaluate_whenSeveralThreadsShareTrack_givesSameResultsAsOneThread(final Fixture<T> fixture)
            throws Exception {
        for (final var mode : KeyframeTrackMode.values()) {
            final var track = track(mode, fixture);
            final var expected = evaluateAll(track, fixture);
            final var tasks = new ArrayList<Callable<List<double[]>>>();
            for (var i = 0; i < THREADS; i++) {
                tasks.add(() -> evaluateAll(track, fixture));
            }

            try (final var executor = Executors.newFixedThreadPool(THREADS)) {
                for (final var future : executor.invokeAll(tasks)) {
                    final var actual = future.get();
                    for (var i = 0; i < expected.size(); i++) {
                        assertArrayEquals(expected.get(i), actual.get(i));
                    }
                }
            }
        }
    }

    /**
     * A track of a type without rotation returns the mode and the keyframes it was created with, and null for the
     * arrays of the other modes. Keyframes having a negative dot product are not negated.
     *
     * @param mode mode of the track.
     */
    @ParameterizedTest
    @EnumSource(KeyframeTrackMode.class)
    void getters_whenTypeHasNoRotation_returnKeyframesGivenAtCreation(final KeyframeTrackMode mode) {
        final var type = KeyframeType.vector(2);
        final var values = new double[]{1.0, 2.0, -1.0, -2.0, 3.0, 4.0};
        final var inTangents = perturbation(values.length, 1);
        final var outTangents = perturbation(values.length, 2);
        final var startTimes = new double[]{time(0, START_CONTROL), time(1, START_CONTROL)};
        final var startValues = controlValues(values, 2, 0, 3);
        final var endTimes = new double[]{time(0, END_CONTROL), time(1, END_CONTROL)};
        final var endValues = controlValues(values, 2, 1, 4);

        final var track = create(mode, type, TIMES, values, inTangents, outTangents, startTimes, startValues,
                endTimes, endValues);

        final var hermite = mode == KeyframeTrackMode.HERMITE;
        final var bezier = mode == KeyframeTrackMode.BEZIER;
        assertEquals(mode, track.getMode());
        assertArrayEquals(TIMES, track.getTimes());
        assertArrayEquals(values, track.getValues());
        assertArrayEquals(hermite ? inTangents : null, track.getInTangents());
        assertArrayEquals(hermite ? outTangents : null, track.getOutTangents());
        assertArrayEquals(bezier ? startTimes : null, track.getStartControlTimes());
        assertArrayEquals(bezier ? startValues : null, track.getStartControlValues());
        assertArrayEquals(bezier ? endTimes : null, track.getEndControlTimes());
        assertArrayEquals(bezier ? endValues : null, track.getEndControlValues());
    }

    /**
     * A track created from a list of values returns their components packed, one keyframe after another.
     *
     * @param mode mode of the track.
     */
    @ParameterizedTest
    @EnumSource(KeyframeTrackMode.class)
    void getValues_whenTrackIsCreatedFromList_returnsPackedComponents(final KeyframeTrackMode mode) {
        final var points = new ArrayList<Point3D>();
        final var expected = new double[KEYFRAMES * Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH];
        for (var k = 0; k < KEYFRAMES; k++) {
            final var offset = k * Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;
            expected[offset] = 1.0 + k;
            expected[offset + 1] = 3.0 - k;
            expected[offset + 2] = -2.0 * k;
            points.add(new InhomogeneousPoint3D(expected[offset], expected[offset + 1], expected[offset + 2]));
        }

        final var track = track(mode, fixture("points", KeyframeType.POINT_3D, points, InhomogeneousPoint3D::new,
                ERROR));

        assertEquals(mode, track.getMode());
        assertArrayEquals(TIMES, track.getTimes());
        assertArrayEquals(expected, track.getValues());
    }

    /**
     * Control times given per component are returned as given, even when they are outside their segment.
     */
    @Test
    void getStartControlTimes_whenTimesAreGivenPerComponent_returnsThem() {
        final var type = KeyframeType.vector(2);
        final var values = new double[KEYFRAMES * 2];
        final var control = new double[(KEYFRAMES - 1) * 2];
        final var startTimes = new double[]{
                time(0, START_CONTROL), TIMES[0] - 1.0, time(1, START_CONTROL), time(1, HALF)};
        final var endTimes = new double[]{
                time(0, END_CONTROL), time(0, HALF), TIMES[KEYFRAMES - 1] + 1.0, time(1, END_CONTROL)};

        final var track = KeyframeTrack.bezier(type, TIMES, values, startTimes, control, endTimes, control);

        assertArrayEquals(startTimes, track.getStartControlTimes());
        assertArrayEquals(endTimes, track.getEndControlTimes());
    }

    /**
     * A B&eacute;zier track with a single keyframe has empty control arrays.
     */
    @Test
    void getStartControlValues_whenSingleKeyframe_returnsEmptyArray() {
        final var none = new double[0];

        final var track = KeyframeTrack.bezier(KeyframeType.vector(2), new double[]{TIMES[0]}, new double[2], none,
                none, none, none);

        assertArrayEquals(none, track.getStartControlTimes());
        assertArrayEquals(none, track.getStartControlValues());
        assertArrayEquals(none, track.getEndControlTimes());
        assertArrayEquals(none, track.getEndControlValues());
    }

    /**
     * Rotations having a negative dot product with the previous one are returned negated, together with their
     * tangents and control values, and a track created with the returned arrays is equivalent.
     *
     * @param mode mode of the track.
     */
    @ParameterizedTest
    @EnumSource(KeyframeTrackMode.class)
    void getters_whenConsecutiveRotationsHaveNegativeDotProduct_returnAlignedSigns(final KeyframeTrackMode mode) {
        final var quaternions = new ArrayList<Quaternion>();
        for (var k = 0; k < KEYFRAMES; k++) {
            quaternions.add(quaternion(0.2 + 0.7 * k));
        }

        assertAlignedSigns(mode, fixture("quaternion", KeyframeType.QUATERNION, quaternions, Quaternion::new, ERROR));
        assertAlignedSigns(mode, fixture("metric", KeyframeType.METRIC_TRANSFORMATION_3D, metricTransformations(),
                MetricTransformation3D::new, ERROR));
    }

    /**
     * Modifying the arrays returned by a track has no effect on it.
     *
     * @param mode mode of the track.
     */
    @ParameterizedTest
    @EnumSource(KeyframeTrackMode.class)
    void getters_whenReturnedArrayIsModified_doNotChangeTrack(final KeyframeTrackMode mode) {
        final var fixture = fixture("metric", KeyframeType.METRIC_TRANSFORMATION_3D, metricTransformations(),
                MetricTransformation3D::new, ERROR);
        final var track = track(mode, fixture);
        final var expectedArrays = arrays(track);
        final var expected = evaluateAll(track, fixture);
        final var before = track.createEvaluator();

        for (final var array : arrays(track)) {
            if (array != null) {
                Arrays.fill(array, OVERWRITTEN_VALUE);
            }
        }

        assertArrays(expectedArrays, arrays(track));
        final var after = track.createEvaluator();
        final var result = fixture.results().get();
        final var times = sampleTimes();
        for (var i = 0; i < times.length; i++) {
            before.evaluate(times[i], result);
            assertArrayEquals(expected.get(i), components(fixture.type(), result));
            after.evaluate(times[i], result);
            assertArrayEquals(expected.get(i), components(fixture.type(), result));
        }
    }

    /**
     * Null arguments of the factories are rejected, including null values.
     */
    @Test
    void factories_whenArgumentIsNull_throwsIllegalArgumentException() {
        final var type = KeyframeType.vector(1);
        final var times = new double[]{0.0, 1.0};
        final var list = List.of(new double[1], new double[1]);
        final var withNull = Arrays.asList(new double[1], null);
        final var packed = new double[2];
        final var control = new double[1];
        final List<double[]> nullList = null;
        final double[] nullArray = null;

        assertInvalid(() -> KeyframeTrack.step(null, times, list));
        assertInvalid(() -> KeyframeTrack.step(null, times, packed));
        assertInvalid(() -> KeyframeTrack.step(type, null, list));
        assertInvalid(() -> KeyframeTrack.step(type, null, packed));
        assertInvalid(() -> KeyframeTrack.step(type, times, nullList));
        assertInvalid(() -> KeyframeTrack.step(type, times, nullArray));
        assertInvalid(() -> KeyframeTrack.step(type, times, withNull));
        assertInvalid(() -> KeyframeTrack.linear(null, times, list));
        assertInvalid(() -> KeyframeTrack.linear(type, null, packed));
        assertInvalid(() -> KeyframeTrack.linear(type, times, nullList));
        assertInvalid(() -> KeyframeTrack.linear(type, times, nullArray));
        assertInvalid(() -> KeyframeTrack.linear(type, times, withNull));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, nullList, packed, packed));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, nullArray, packed, packed));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, withNull, packed, packed));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, list, null, packed));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, list, packed, null));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, packed, null, packed));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, nullList, control, control, control, control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, nullArray, control, control, control, control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, withNull, control, control, control, control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, null, control, control, control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, control, null, control, control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, control, control, null, control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, control, control, control, null));
        assertInvalid(() -> KeyframeTrack.bezier(type, null, packed, control, control, control, control));
    }

    /**
     * Empty tracks and wrong numbers of values, tangents or control points are rejected.
     */
    @Test
    void factories_whenLengthsAreWrong_throwsIllegalArgumentException() {
        final var type = KeyframeType.vector(2);
        final var times = new double[]{0.0, 1.0};
        final var none = new double[0];
        final var values = new double[4];
        final var wrong = new double[3];
        final var control = new double[2];
        final var list = List.of(new double[2], new double[2]);

        assertInvalid(() -> KeyframeTrack.step(type, none, List.of()));
        assertInvalid(() -> KeyframeTrack.linear(type, none, none));
        assertInvalid(() -> KeyframeTrack.step(type, times, List.of(new double[2])));
        assertInvalid(() -> KeyframeTrack.step(type, times, List.of(new double[2], new double[1])));
        assertInvalid(() -> KeyframeTrack.step(type, times, wrong));
        assertInvalid(() -> KeyframeTrack.linear(type, times, new double[5]));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, list, wrong, values));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, list, values, wrong));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, wrong, control, wrong, control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, new double[1], wrong, new double[1], control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, new double[1], control, new double[1], wrong));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, new double[1], control, control, control));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, control, control, new double[1], control));
    }

    /**
     * Numbers of components that overflow an integer are rejected.
     */
    @Test
    void factories_whenNumberOfComponentsOverflows_throwsIllegalArgumentException() {
        final var type = KeyframeType.vector(Integer.MAX_VALUE);
        final var times = new double[]{0.0, 1.0};
        final var list = List.of(new double[0], new double[0]);
        // the number of components of both keyframes is -2 when computed as an int
        final var packed = new double[0];

        assertInvalid(() -> KeyframeTrack.step(type, times, list));
        assertInvalid(() -> KeyframeTrack.step(type, times, packed));
    }

    /**
     * Times that are repeated, decreasing or not finite are rejected, in every mode.
     *
     * @param second time of the second keyframe.
     */
    @ParameterizedTest
    @ValueSource(doubles = {1.0, 0.0, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void factories_whenTimesAreInvalid_throwsIllegalArgumentException(final double second) {
        final var type = KeyframeType.vector(1);
        final var times = new double[]{1.0, second};
        final var values = new double[2];
        final var control = new double[1];

        assertInvalid(() -> KeyframeTrack.step(type, times, values));
        assertInvalid(() -> KeyframeTrack.linear(type, times, values));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, values, values, values));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, values, control, control, control, control));
    }

    /**
     * Packed or listed values that cannot be interpolated are rejected.
     */
    @Test
    void factories_whenValuesCannotBeInterpolated_throwsIllegalArgumentException() {
        final var times = new double[]{0.0};

        assertInvalid(() -> KeyframeTrack.linear(KeyframeType.QUATERNION, times, new double[4]));
        assertInvalid(() -> KeyframeTrack.linear(KeyframeType.POINT_2D, times, new double[]{Double.NaN, 0.0}));
        assertInvalid(() -> KeyframeTrack.linear(KeyframeType.POINT_2D, times,
                List.of(new HomogeneousPoint2D(1.0, 1.0, 0.0))));
        assertInvalid(() -> KeyframeTrack.linear(KeyframeType.EUCLIDEAN_TRANSFORMATION_3D, times,
                List.of(new EuclideanTransformation3D(new double[]{Double.NaN, 0.0, 0.0}))));
    }

    /**
     * Vectors with a component that is not finite are rejected in every mode, both listed and packed.
     *
     * @param value value of the wrong component.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void factories_whenVectorValueIsNotFinite_throwsIllegalArgumentException(final double value) {
        assertInvalidInEveryMode(KeyframeType.vector(2), List.of(new double[2], new double[]{0.0, value}),
                new double[]{0.0, 0.0, 0.0, value});
        assertInvalidInEveryMode(KeyframeType.floatVector(2),
                List.of(new float[2], new float[]{0.0f, (float) value}), new double[]{0.0, 0.0, 0.0, value});
    }

    /**
     * Incoming and outgoing tangents with a component that is not finite are rejected.
     *
     * @param value value of the wrong component.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void hermite_whenTangentIsNotFinite_throwsIllegalArgumentException(final double value) {
        assertInvalidTangents(KeyframeType.vector(2), new double[]{1.0, 2.0}, value);
        assertInvalidTangents(KeyframeType.QUATERNION,
                components(KeyframeType.QUATERNION, new Quaternion()), value);
        assertInvalidTangents(KeyframeType.METRIC_TRANSFORMATION_3D,
                components(KeyframeType.METRIC_TRANSFORMATION_3D, new MetricTransformation3D(1.0)), value);
    }

    /**
     * Times and values of control points with a component that is not finite are rejected, with shared times and with
     * times per component.
     *
     * @param value value of the wrong component.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void bezier_whenControlPointIsNotFinite_throwsIllegalArgumentException(final double value) {
        assertInvalidControlPoints(KeyframeType.vector(2), new double[]{1.0, 2.0}, value);
        assertInvalidControlPoints(KeyframeType.QUATERNION,
                components(KeyframeType.QUATERNION, new Quaternion()), value);
        assertInvalidControlPoints(KeyframeType.METRIC_TRANSFORMATION_3D,
                components(KeyframeType.METRIC_TRANSFORMATION_3D, new MetricTransformation3D(1.0)), value);
    }

    /**
     * A NaN time and invalid results are rejected, without modifying the result.
     */
    @Test
    void evaluate_whenTimeIsNaNOrResultIsInvalid_throwsIllegalArgumentException() {
        final var times = new double[]{0.0};
        final var evaluator = KeyframeTrack.linear(KeyframeType.vector(2), times, new double[]{1.0, 2.0})
                .createEvaluator();
        final var result = new double[]{3.0, 4.0};
        final var wrong = new double[3];
        final var euclidean = KeyframeTrack.linear(KeyframeType.EUCLIDEAN_TRANSFORMATION_3D, times,
                List.of(new EuclideanTransformation3D())).createEvaluator();
        final var metric = new MetricTransformation3D(2.0);

        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(Double.NaN, result));
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, null));
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, wrong));
        assertThrows(IllegalArgumentException.class, () -> euclidean.evaluate(0.0, metric));

        assertArrayEquals(new double[]{3.0, 4.0}, result);
        assertArrayEquals(new double[3], wrong);
        assertEquals(2.0, metric.getScale());
    }

    /**
     * Results of another model of distortion are rejected, without modifying them.
     */
    @Test
    void evaluate_whenResultHasAnotherModel_throwsIllegalArgumentException() {
        // the template of a type is only used to create it
        final var template = new RadialDistortion(0.1, 0.2);
        final var type = KeyframeType.distortion(template);
        template.setKParams(new double[]{1.0});

        final var times = new double[]{0.0};
        final var valid = new RadialDistortion(0.1, 0.2);
        final var shorter = new RadialDistortion(new double[]{0.1});
        final var inverse = new InverseDistortion(new RadialDistortion(0.1, 0.2));
        final var evaluator = KeyframeTrack.linear(type, times, List.<Distortion>of(valid)).createEvaluator();
        final var other = new DivisionDistortion(0.7);
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, shorter));
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, inverse));
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, other));
        assertThrows(IllegalArgumentException.class, () -> evaluator.evaluate(0.0, null));
        assertEquals(0.7, other.getLambda());
        assertArrayEquals(new double[]{0.1}, shorter.getParameters());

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
                assertArrayEquals(expected.getValues(), rotation.getValues(), ROTATION_ERROR);
            }
        }
    }

    /**
     * Provides keyframes of every type. Rotations of transformations and cameras are of the three classes, and
     * cameras are not decomposed. There are keyframes of every model of distortion, and of distorted cameras.
     *
     * @return the fixtures.
     */
    private static List<Fixture<?>> fixtures() {
        final var points2D = new ArrayList<Point2D>();
        final var points3D = new ArrayList<Point3D>();
        final var vectors = new ArrayList<double[]>();
        final var floatVectors = new ArrayList<float[]>();
        final var quaternions = new ArrayList<Quaternion>();
        final var euclidean = new ArrayList<EuclideanTransformation3D>();
        final var cameras = new ArrayList<PinholeCamera>();
        for (var k = 0; k < KEYFRAMES; k++) {
            points2D.add(new HomogeneousPoint2D(1.0 + k, 3.0 - k, 0.5));
            points3D.add(new InhomogeneousPoint3D(1.0 + k, 3.0 - k, k * k));
            vectors.add(new double[]{k, -k, 2.0 * k, 1.0, 0.5 * k, 3.0});
            floatVectors.add(new float[]{k, 1.5f * k, -2.0f});
            quaternions.add(quaternion(0.2 + 0.7 * k));
            euclidean.add(new EuclideanTransformation3D(rotation(k), new double[]{k, 2.0, -k}));
            try {
                cameras.add(new PinholeCamera(new PinholeCamera(
                        new PinholeCameraIntrinsicParameters(100.0 + 10.0 * k, 120.0 + 5.0 * k, 10.0 + k, 20.0, 0.1),
                        rotation(k), new InhomogeneousPoint3D(k, 1.0, -2.0 * k)).getInternalMatrix()));
            } catch (final Exception e) {
                throw new IllegalStateException(e);
            }
        }

        final var result = new ArrayList<Fixture<?>>(List.of(
                fixture("point2D", KeyframeType.POINT_2D, points2D, InhomogeneousPoint2D::new, ERROR),
                fixture("point3D", KeyframeType.POINT_3D, points3D, HomogeneousPoint3D::new, ERROR),
                fixture("vector", KeyframeType.vector(6), vectors, () -> new double[6], ERROR),
                fixture("floatVector", KeyframeType.floatVector(3), floatVectors, () -> new float[3], FLOAT_ERROR),
                fixture("quaternion", KeyframeType.QUATERNION, quaternions, Quaternion::new, ERROR),
                fixture("euclidean", KeyframeType.EUCLIDEAN_TRANSFORMATION_3D, euclidean,
                        EuclideanTransformation3D::new, ERROR),
                fixture("metric", KeyframeType.METRIC_TRANSFORMATION_3D, metricTransformations(),
                        MetricTransformation3D::new, ERROR),
                fixture("camera", KeyframeType.PINHOLE_CAMERA, cameras, PinholeCamera::new, CAMERA_ERROR)));
        for (final var kind : DistortionKind.values()) {
            result.add(distortionFixture(kind.name(), kind, false));
            result.add(distortedCameraFixture("distortedCamera " + kind.name(), kind, false, cameras));
        }
        result.add(distortionFixture("inverse", DistortionKind.BROWN_CONRADY_DISTORTION, true));
        result.add(distortionFixture("inverse radial", DistortionKind.BROWN_RADIAL_DISTORTION, true));
        result.add(distortedCameraFixture("distortedCamera inverse", DistortionKind.DIVISION_DISTORTION, true,
                cameras));
        return result;
    }

    /**
     * Creates the fixture of a model of distortion.
     *
     * @param name    name of the fixture.
     * @param kind    kind of distortion.
     * @param inverse true to wrap distortions into inverse ones.
     * @return the fixture.
     */
    private static Fixture<Distortion> distortionFixture(final String name, final DistortionKind kind,
                                                         final boolean inverse) {
        final var keyframes = new ArrayList<Distortion>();
        for (var k = 0; k < KEYFRAMES; k++) {
            keyframes.add(distortion(kind, inverse, k));
        }
        return new Fixture<>(name, KeyframeType.distortion(distortion(kind, inverse, 0)), keyframes,
                () -> distortion(kind, inverse, 0), KeyframeTrackTest::state, ERROR);
    }

    /**
     * Creates the fixture of distorted cameras of a model of distortion.
     *
     * @param name    name of the fixture.
     * @param kind    kind of distortion.
     * @param inverse true to wrap distortions into inverse ones.
     * @param cameras cameras of the keyframes.
     * @return the fixture.
     */
    private static Fixture<DistortedPinholeCamera> distortedCameraFixture(
            final String name, final DistortionKind kind, final boolean inverse,
            final List<PinholeCamera> cameras) {
        final var keyframes = new ArrayList<DistortedPinholeCamera>();
        for (var k = 0; k < KEYFRAMES; k++) {
            keyframes.add(new DistortedPinholeCamera(cameras.get(k), distortion(kind, inverse, k)));
        }
        return new Fixture<>(name, KeyframeType.distortedPinholeCamera(distortion(kind, inverse, 0)), keyframes,
                () -> new DistortedPinholeCamera(new PinholeCamera(), distortion(kind, inverse, 0)),
                KeyframeTrackTest::state, CAMERA_ERROR);
    }

    /**
     * Creates the distortion of a keyframe.
     *
     * @param kind     kind of distortion.
     * @param inverse  true to wrap it into an inverse one.
     * @param keyframe index of the keyframe.
     * @return the distortion.
     */
    private static Distortion distortion(final DistortionKind kind, final boolean inverse, final int keyframe) {
        final var length = switch (kind) {
            case BROWN_RADIAL_DISTORTION -> 3;
            default -> kind.getNumParameters();
        };
        final var parameters = new double[length];
        for (var i = 0; i < length; i++) {
            // within the valid range of every model, the field of view one included
            parameters[i] = 0.5 + 0.1 * keyframe + 0.01 * i;
        }
        final var result = Distortion.create(kind, parameters);
        if (result instanceof RadialDistortion radial) {
            try {
                radial.setIntrinsic(new InhomogeneousPoint2D(1.0 + keyframe, 2.0 - keyframe), 100.0 + keyframe,
                        110.0 - keyframe, 0.1 * keyframe);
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
                quaternion(0.3 + 0.4 * index), new InhomogeneousPoint3D(index, 2.0, -3.0));
    }

    /**
     * Creates a distorted camera.
     *
     * @param kind  kind of distortion.
     * @param index value changing its parameters.
     * @return the distorted camera.
     */
    private static DistortedPinholeCamera distortedCamera(final DistortionKind kind, final int index) {
        return new DistortedPinholeCamera(camera(index), distortion(kind, false, index));
    }

    /**
     * Creates a fixture whose state is obtained from the class of its values.
     *
     * @param name      name of the fixture.
     * @param type      type of the values.
     * @param keyframes values of the keyframes.
     * @param results   supplier of result instances.
     * @param tolerance tolerance of values.
     * @param <T>       type of the values.
     * @return the fixture.
     */
    private static <T> Fixture<T> fixture(final String name, final KeyframeType<T> type, final List<T> keyframes,
                                          final Supplier<T> results, final double tolerance) {
        return new Fixture<>(name, type, keyframes, results, KeyframeTrackTest::state, tolerance);
    }

    /**
     * Gets the whole state of a keyframe, without using the types being tested.
     *
     * @param value keyframe.
     * @return the state.
     */
    private static double[] state(final Object value) {
        return switch (value) {
            case HomogeneousPoint2D p -> new double[]{p.getHomX(), p.getHomY(), p.getW()};
            case Point3D p -> new double[]{p.getInhomX(), p.getInhomY(), p.getInhomZ()};
            case double[] v -> v.clone();
            case float[] v -> new double[]{v[0], v[1], v[2]};
            case Quaternion q -> q.getValues();
            case EuclideanTransformation3D t -> {
                final var q = t.getRotation().toQuaternion();
                final var scale = t instanceof MetricTransformation3D m ? m.getScale() : 1.0;
                yield new double[]{t.getTranslation()[0], t.getTranslation()[1], t.getTranslation()[2], q.getA(),
                        q.getB(), q.getC(), q.getD(), scale, t.getRotation().getType().ordinal()};
            }
            case PinholeCamera c -> {
                final var buffer = c.getInternalMatrix().getBuffer();
                final var result = Arrays.copyOf(buffer, buffer.length + 1);
                result[buffer.length] = c.areIntrinsicParametersAvailable() || c.isCameraRotationAvailable()
                        || c.isCameraCenterAvailable() || c.isNormalized() ? 1.0 : 0.0;
                yield result;
            }
            case Distortion d -> distortionState(d);
            case DistortedPinholeCamera c -> {
                final var camera = state(c.getCamera());
                final var distortion = distortionState(c.getDistortion());
                final var result = Arrays.copyOf(camera, camera.length + distortion.length);
                System.arraycopy(distortion, 0, result, camera.length, distortion.length);
                yield result;
            }
            default -> throw new IllegalStateException();
        };
    }

    /**
     * Gets the whole state of a distortion.
     *
     * @param value distortion.
     * @return the state.
     */
    private static double[] distortionState(final Distortion value) {
        final var inner = value instanceof InverseDistortion inverse ? inverse.getDistortion() : value;
        final var parameters = inner.getParameters();
        if (inner instanceof RadialDistortion radial) {
            final var result = Arrays.copyOf(parameters, parameters.length + 5);
            result[parameters.length] = radial.getCenter().getInhomX();
            result[parameters.length + 1] = radial.getCenter().getInhomY();
            result[parameters.length + 2] = radial.getHorizontalFocalLength();
            result[parameters.length + 3] = radial.getVerticalFocalLength();
            result[parameters.length + 4] = radial.getSkew();
            return result;
        }
        return parameters;
    }

    /**
     * Creates the metric transformations used as keyframes.
     *
     * @return the transformations.
     */
    private static List<MetricTransformation3D> metricTransformations() {
        final var result = new ArrayList<MetricTransformation3D>();
        for (var k = 0; k < KEYFRAMES; k++) {
            result.add(new MetricTransformation3D(rotation(k), new double[]{-k, k, 1.0}, 1.0 + k));
        }
        return result;
    }

    /**
     * Creates a rotation as a quaternion.
     *
     * @param theta rotation angle.
     * @return the rotation.
     */
    private static Quaternion quaternion(final double theta) {
        return new Quaternion(new double[]{0.0, 0.6, 0.8}, theta);
    }

    /**
     * Creates the rotation of a keyframe, whose class depends on the keyframe.
     *
     * @param keyframe index of the keyframe.
     * @return the rotation.
     */
    private static Rotation3D rotation(final int keyframe) {
        final var result = Rotation3D.create(Rotation3DType.values()[keyframe % Rotation3DType.values().length]);
        result.setAxisAndRotation(new double[]{0.0, 0.6, 0.8}, 0.2 + 0.7 * keyframe);
        return result;
    }

    /**
     * Creates a track of a fixture in a given mode.
     *
     * @param mode    mode of the track.
     * @param fixture values of the keyframes.
     * @param <T>     type of the values.
     * @return the track.
     */
    private static <T> KeyframeTrack<T> track(final KeyframeTrackMode mode, final Fixture<T> fixture) {
        final var type = fixture.type();
        final var keyframes = fixture.keyframes();
        final var length = KEYFRAMES * type.getNumberOfComponents();
        return switch (mode) {
            case STEP -> KeyframeTrack.step(type, TIMES, keyframes);
            case LINEAR -> KeyframeTrack.linear(type, TIMES, keyframes);
            case HERMITE -> KeyframeTrack.hermite(type, TIMES, keyframes, perturbation(length, 1),
                    perturbation(length, 2));
            case BEZIER -> {
                final var values = aligned(fixture);
                final var components = type.getNumberOfComponents();
                yield KeyframeTrack.bezier(type, TIMES, keyframes,
                        new double[]{time(0, START_CONTROL), time(1, START_CONTROL)},
                        controlValues(values, components, 0, 3),
                        new double[]{time(0, END_CONTROL), time(1, END_CONTROL)},
                        controlValues(values, components, 1, 4));
            }
        };
    }

    /**
     * Creates a track of a given mode from packed arrays. Arrays which the mode does not have are ignored.
     *
     * @param mode        mode of the track.
     * @param type        type of the values.
     * @param times       times of the keyframes.
     * @param values      values of the keyframes.
     * @param inTangents  incoming tangents.
     * @param outTangents outgoing tangents.
     * @param startTimes  times of the start control points.
     * @param startValues values of the start control points.
     * @param endTimes    times of the end control points.
     * @param endValues   values of the end control points.
     * @param <T>         type of the values.
     * @return the track.
     */
    private static <T> KeyframeTrack<T> create(
            final KeyframeTrackMode mode, final KeyframeType<T> type, final double[] times, final double[] values,
            final double[] inTangents, final double[] outTangents, final double[] startTimes,
            final double[] startValues, final double[] endTimes, final double[] endValues) {
        return switch (mode) {
            case STEP -> KeyframeTrack.step(type, times, values);
            case LINEAR -> KeyframeTrack.linear(type, times, values);
            case HERMITE -> KeyframeTrack.hermite(type, times, values, inTangents, outTangents);
            case BEZIER -> KeyframeTrack.bezier(type, times, values, startTimes, startValues, endTimes, endValues);
        };
    }

    /**
     * Gets all the arrays returned by a track.
     *
     * @param track track.
     * @return the arrays, including null ones.
     */
    private static List<double[]> arrays(final KeyframeTrack<?> track) {
        return Arrays.asList(track.getTimes(), track.getValues(), track.getInTangents(), track.getOutTangents(),
                track.getStartControlTimes(), track.getStartControlValues(), track.getEndControlTimes(),
                track.getEndControlValues());
    }

    /**
     * Asserts that two lists of arrays are exactly equal.
     *
     * @param expected expected arrays.
     * @param actual   actual arrays.
     */
    private static void assertArrays(final List<double[]> expected, final List<double[]> actual) {
        assertEquals(expected.size(), actual.size());
        for (var i = 0; i < expected.size(); i++) {
            assertArrayEquals(expected.get(i), actual.get(i), "array " + i);
        }
    }

    /**
     * Asserts that a track created with the second keyframe negated returns arrays with aligned signs, and that a
     * track created with them is equivalent.
     *
     * @param mode    mode of the track.
     * @param fixture values of a type having a rotation.
     * @param <T>     type of the values.
     */
    private static <T> void assertAlignedSigns(final KeyframeTrackMode mode, final Fixture<T> fixture) {
        final var type = fixture.type();
        final var components = type.getNumberOfComponents();
        final var position = type.getRotationPosition();
        // rotation of the second keyframe, and of the segment starting at it
        final var second = components + position;
        final var expectedValues = aligned(fixture);
        final var values = negate(expectedValues, second);
        final var inTangents = perturbation(values.length, 1);
        final var outTangents = perturbation(values.length, 2);
        final var startTimes = new double[]{time(0, START_CONTROL), time(1, START_CONTROL)};
        final var startValues = controlValues(expectedValues, components, 0, 3);
        final var endTimes = new double[]{time(0, END_CONTROL), time(1, END_CONTROL)};
        final var endValues = controlValues(expectedValues, components, 1, 4);

        final var track = create(mode, type, TIMES, values, inTangents, outTangents, startTimes, startValues,
                endTimes, endValues);

        final var hermite = mode == KeyframeTrackMode.HERMITE;
        final var bezier = mode == KeyframeTrackMode.BEZIER;
        final var expected = Arrays.asList(TIMES, expectedValues,
                hermite ? negate(inTangents, second) : null,
                hermite ? negate(outTangents, second) : null,
                bezier ? startTimes : null,
                bezier ? negate(startValues, second) : null,
                bezier ? endTimes : null,
                // the segment ending at the second keyframe is the first one
                bezier ? negate(endValues, position) : null);
        assertArrays(expected, arrays(track));

        final var other = create(track.getMode(), type, track.getTimes(), track.getValues(), track.getInTangents(),
                track.getOutTangents(), track.getStartControlTimes(), track.getStartControlValues(),
                track.getEndControlTimes(), track.getEndControlValues());
        assertArrays(expected, arrays(other));
        final var expectedResults = evaluateAll(track, fixture);
        assertArrays(expectedResults, evaluateAll(other, fixture));
    }

    /**
     * Creates a track of rotations from packed values.
     *
     * @param mode        mode of the track.
     * @param values      values of the keyframes.
     * @param inTangents  incoming tangents.
     * @param outTangents outgoing tangents.
     * @param startValues values of the start control points.
     * @param endValues   values of the end control points.
     * @return the track.
     */
    private static KeyframeTrack<Quaternion> quaternionTrack(
            final KeyframeTrackMode mode, final double[] values, final double[] inTangents, final double[] outTangents,
            final double[] startValues, final double[] endValues) {
        final var type = KeyframeType.QUATERNION;
        return switch (mode) {
            case STEP -> KeyframeTrack.step(type, TIMES, values);
            case LINEAR -> KeyframeTrack.linear(type, TIMES, values);
            case HERMITE -> KeyframeTrack.hermite(type, TIMES, values, inTangents, outTangents);
            case BEZIER -> KeyframeTrack.bezier(type, TIMES, values,
                    new double[]{time(0, START_CONTROL), time(1, START_CONTROL)}, startValues,
                    new double[]{time(0, END_CONTROL), time(1, END_CONTROL)}, endValues);
        };
    }

    /**
     * Gets a copy of an array with a quaternion negated, if it is within the array.
     *
     * @param array  array.
     * @param offset position of the quaternion.
     * @return the copy.
     */
    private static double[] negate(final double[] array, final int offset) {
        final var result = array.clone();
        if (offset >= 0 && offset < result.length) {
            for (var i = offset; i < offset + Quaternion.N_PARAMS; i++) {
                result[i] = -result[i];
            }
        }
        return result;
    }

    /**
     * Gets the components of a value.
     *
     * @param type  type of the value.
     * @param value value.
     * @param <T>   type of the value.
     * @return the components.
     */
    private static <T> double[] components(final KeyframeType<T> type, final T value) {
        final var result = new double[type.getNumberOfComponents()];
        type.read(value, result, 0);
        return result;
    }

    /**
     * Gets the packed components of the keyframes of a fixture, with the signs of their rotations aligned.
     *
     * @param fixture fixture.
     * @return the components.
     */
    private static <T> double[] aligned(final Fixture<T> fixture) {
        final var type = fixture.type();
        final var components = type.getNumberOfComponents();
        final var rotation = type.getRotationPosition();
        final var result = new double[KEYFRAMES * components];
        for (var k = 0; k < KEYFRAMES; k++) {
            type.read(fixture.keyframes().get(k), result, k * components);
            if (k > 0 && rotation >= 0) {
                final var offset = k * components + rotation;
                var dot = 0.0;
                for (var i = offset; i < offset + Quaternion.N_PARAMS; i++) {
                    dot += result[i] * result[i - components];
                }
                if (dot < 0.0) {
                    for (var i = offset; i < offset + Quaternion.N_PARAMS; i++) {
                        result[i] = -result[i];
                    }
                }
            }
        }
        return result;
    }

    /**
     * Gets the components of a keyframe from the packed ones.
     *
     * @param values   packed components.
     * @param fixture  fixture.
     * @param keyframe index of the keyframe.
     * @return the components of the keyframe.
     */
    private static double[] component(final double[] values, final Fixture<?> fixture, final int keyframe) {
        final var components = fixture.type().getNumberOfComponents();
        return Arrays.copyOfRange(values, keyframe * components, (keyframe + 1) * components);
    }

    /**
     * Creates small deterministic values, used as tangents or offsets of control points.
     *
     * @param length number of values.
     * @param seed   value changing the sequence.
     * @return the values.
     */
    private static double[] perturbation(final int length, final int seed) {
        final var result = new double[length];
        for (var i = 0; i < length; i++) {
            result[i] = 0.05 * Math.sin((i + 1.0) * seed);
        }
        return result;
    }

    /**
     * Creates the values of one control point of every segment.
     *
     * @param values     packed values of the keyframes.
     * @param components number of components.
     * @param keyframe   0 for the start control points, 1 for the end ones.
     * @param seed       value changing the sequence of offsets.
     * @return the values.
     */
    private static double[] controlValues(final double[] values, final int components, final int keyframe,
                                          final int seed) {
        final var result = perturbation(values.length - components, seed);
        for (var i = 0; i < result.length; i++) {
            result[i] += values[i + keyframe * components];
        }
        return result;
    }

    /**
     * Gets the time at a fraction of a segment.
     *
     * @param segment  segment.
     * @param fraction fraction of the segment.
     * @return the time.
     */
    private static double time(final int segment, final double fraction) {
        return TIMES[segment] + fraction * (TIMES[segment + 1] - TIMES[segment]);
    }

    /**
     * Gets increasing times covering the keyframes and a bit more on each side.
     *
     * @return the times.
     */
    private static double[] sampleTimes() {
        final var result = new double[SAMPLES];
        for (var i = 0; i < SAMPLES; i++) {
            result[i] = 0.5 + 3.0 * i / (SAMPLES - 1);
        }
        return result;
    }

    /**
     * Evaluates a cubic B&eacute;zier polynomial.
     *
     * @param s  parameter.
     * @param p0 first point.
     * @param p1 first control point.
     * @param p2 second control point.
     * @param p3 last point.
     * @return the value.
     */
    private static double bezier(final double s, final double p0, final double p1, final double p2,
                                 final double p3) {
        final var r = 1.0 - s;
        return r * r * r * p0 + 3.0 * r * r * s * p1 + 3.0 * r * s * s * p2 + s * s * s * p3;
    }

    /**
     * Indicates whether a component belongs to the rotation.
     *
     * @param rotation  position of the rotation, or -1.
     * @param component component.
     * @return true if it belongs to the rotation.
     */
    private static boolean isRotation(final int rotation, final int component) {
        return rotation >= 0 && component >= rotation && component < rotation + Quaternion.N_PARAMS;
    }

    /**
     * Normalizes the rotation of some components, if any.
     *
     * @param values components.
     * @param type   type of the components.
     */
    private static void normalizeRotation(final double[] values, final KeyframeType<?> type) {
        final var rotation = type.getRotationPosition();
        if (rotation < 0) {
            return;
        }
        var sum = 0.0;
        for (var i = rotation; i < rotation + Quaternion.N_PARAMS; i++) {
            sum += values[i] * values[i];
        }
        for (var i = rotation; i < rotation + Quaternion.N_PARAMS; i++) {
            values[i] /= Math.sqrt(sum);
        }
    }

    /**
     * Asserts that two rotations are the same, up to the sign of their quaternions.
     *
     * @param expected  components containing the expected rotation.
     * @param actual    components containing the actual rotation.
     * @param rotation  position of the rotation.
     * @param tolerance tolerance.
     */
    private static void assertRotation(final double[] expected, final double[] actual, final int rotation,
                                       final double tolerance) {
        var dot = 0.0;
        for (var i = rotation; i < rotation + Quaternion.N_PARAMS; i++) {
            dot += expected[i] * actual[i];
        }
        final var sign = dot < 0.0 ? -1.0 : 1.0;
        for (var i = rotation; i < rotation + Quaternion.N_PARAMS; i++) {
            assertEquals(expected[i], sign * actual[i], tolerance);
        }
    }

    /**
     * Asserts the components of a result, comparing rotations up to the sign of their quaternions.
     *
     * @param fixture  fixture.
     * @param expected expected components.
     * @param result   evaluated value.
     * @param <T>      type of the value.
     */
    private static <T> void assertComponents(final Fixture<T> fixture, final double[] expected, final T result) {
        final var rotation = fixture.type().getRotationPosition();
        final var actual = components(fixture.type(), result);
        assertEquals(expected.length, actual.length);
        for (var i = 0; i < expected.length; i++) {
            if (!isRotation(rotation, i)) {
                assertEquals(expected[i], actual[i], fixture.tolerance(), "component " + i);
            }
        }
        if (rotation >= 0) {
            assertRotation(expected, actual, rotation, fixture.tolerance());
        }
    }

    /**
     * Interpolates two values with {@link GeometryInterpolator}.
     *
     * @param a      first value.
     * @param b      second value.
     * @param t      interpolation factor.
     * @param result instance receiving the result.
     */
    private static void interpolate(final Object a, final Object b, final double t, final Object result) {
        switch (result) {
            case Point2D p -> GeometryInterpolator.interpolate((Point2D) a, (Point2D) b, t, p);
            case Point3D p -> GeometryInterpolator.interpolate((Point3D) a, (Point3D) b, t, p);
            case double[] v -> GeometryInterpolator.interpolate((double[]) a, (double[]) b, t, v);
            case float[] v -> GeometryInterpolator.interpolate((float[]) a, (float[]) b, t, v);
            case Quaternion q -> GeometryInterpolator.interpolate((Quaternion) a, (Quaternion) b, t, q);
            case MetricTransformation3D m -> GeometryInterpolator.interpolate((MetricTransformation3D) a,
                    (MetricTransformation3D) b, t, m);
            case EuclideanTransformation3D e -> GeometryInterpolator.interpolate((EuclideanTransformation3D) a,
                    (EuclideanTransformation3D) b, t, e);
            case PinholeCamera c -> GeometryInterpolator.interpolate((PinholeCamera) a, (PinholeCamera) b, t, c);
            case Distortion d -> GeometryInterpolator.interpolate((Distortion) a, (Distortion) b, t, d);
            case DistortedPinholeCamera c -> GeometryInterpolator.interpolate((DistortedPinholeCamera) a,
                    (DistortedPinholeCamera) b, t, c);
            default -> throw new IllegalStateException();
        }
    }

    /**
     * Evaluates a track at all the sample times with a new evaluator and result.
     *
     * @param track   track.
     * @param fixture fixture of the track.
     * @param <T>     type of the values.
     * @return the components of each evaluation.
     */
    private static <T> List<double[]> evaluateAll(final KeyframeTrack<T> track, final Fixture<T> fixture) {
        final var evaluator = track.createEvaluator();
        final var result = fixture.results().get();
        final var values = new ArrayList<double[]>();
        for (final var time : sampleTimes()) {
            evaluator.evaluate(time, result);
            values.add(components(fixture.type(), result));
        }
        return values;
    }

    /**
     * Asserts that creating a track throws {@link IllegalArgumentException}.
     *
     * @param factory creation of a track.
     */
    private static void assertInvalid(final Supplier<KeyframeTrack<?>> factory) {
        assertThrows(IllegalArgumentException.class, factory::get);
    }

    /**
     * Asserts that every factory rejects values, both listed and packed.
     *
     * @param type   type of the values.
     * @param list   listed values of two keyframes.
     * @param packed packed values of the same keyframes.
     * @param <T>    type of the values.
     */
    private static <T> void assertInvalidInEveryMode(final KeyframeType<T> type, final List<T> list,
                                                     final double[] packed) {
        final var times = new double[]{0.0, 1.0};
        final var tangents = new double[packed.length];
        final var controlTimes = new double[]{0.5};
        final var controlValues = new double[type.getNumberOfComponents()];

        assertInvalid(() -> KeyframeTrack.step(type, times, list));
        assertInvalid(() -> KeyframeTrack.step(type, times, packed));
        assertInvalid(() -> KeyframeTrack.linear(type, times, list));
        assertInvalid(() -> KeyframeTrack.linear(type, times, packed));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, list, tangents, tangents));
        assertInvalid(() -> KeyframeTrack.hermite(type, times, packed, tangents, tangents));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, list, controlTimes, controlValues, controlTimes,
                controlValues));
        assertInvalid(() -> KeyframeTrack.bezier(type, times, packed, controlTimes, controlValues, controlTimes,
                controlValues));
    }

    /**
     * Asserts that a Hermite track of two equal keyframes is rejected when any component of any tangent is wrong.
     *
     * @param type  type of the values.
     * @param value components of both keyframes.
     * @param wrong value of the wrong component.
     */
    private static void assertInvalidTangents(final KeyframeType<?> type, final double[] value, final double wrong) {
        final var times = new double[]{0.0, 1.0};
        final var values = twice(value);
        final var tangents = new double[values.length];

        // the track is valid with finite tangents
        KeyframeTrack.hermite(type, times, values, tangents, tangents);

        for (var i = 0; i < tangents.length; i++) {
            final var invalid = with(tangents, i, wrong);
            assertInvalid(() -> KeyframeTrack.hermite(type, times, values, invalid, tangents));
            assertInvalid(() -> KeyframeTrack.hermite(type, times, values, tangents, invalid));
        }
    }

    /**
     * Asserts that a B&eacute;zier track of two equal keyframes is rejected when any time or component of any control
     * point is wrong, with shared times and with times per component.
     *
     * @param type  type of the values.
     * @param value components of both keyframes, also used by the control points.
     * @param wrong value of the wrong time or component.
     */
    private static void assertInvalidControlPoints(final KeyframeType<?> type, final double[] value,
                                                   final double wrong) {
        final var times = new double[]{0.0, 1.0};
        final var values = twice(value);
        for (final var numberOfTimes : new int[]{1, value.length}) {
            final var startTimes = new double[numberOfTimes];
            Arrays.fill(startTimes, START_CONTROL);
            final var endTimes = new double[numberOfTimes];
            Arrays.fill(endTimes, END_CONTROL);

            // the track is valid with finite control points
            KeyframeTrack.bezier(type, times, values, startTimes, value, endTimes, value);

            for (var i = 0; i < numberOfTimes; i++) {
                final var invalidStart = with(startTimes, i, wrong);
                final var invalidEnd = with(endTimes, i, wrong);
                assertInvalid(() -> KeyframeTrack.bezier(type, times, values, invalidStart, value, endTimes, value));
                assertInvalid(() -> KeyframeTrack.bezier(type, times, values, startTimes, value, invalidEnd, value));
            }
            for (var i = 0; i < value.length; i++) {
                final var invalid = with(value, i, wrong);
                assertInvalid(() -> KeyframeTrack.bezier(type, times, values, startTimes, invalid, endTimes, value));
                assertInvalid(() -> KeyframeTrack.bezier(type, times, values, startTimes, value, endTimes, invalid));
            }
        }
    }

    /**
     * Packs the same components twice.
     *
     * @param value components.
     * @return the packed components of two keyframes.
     */
    private static double[] twice(final double[] value) {
        final var result = Arrays.copyOf(value, 2 * value.length);
        System.arraycopy(value, 0, result, value.length, value.length);
        return result;
    }

    /**
     * Gets a copy of an array with one element replaced.
     *
     * @param array    array.
     * @param position position of the element.
     * @param value    new value of the element.
     * @return the copy.
     */
    private static double[] with(final double[] array, final int position, final double value) {
        final var result = array.clone();
        result[position] = value;
        return result;
    }

    /**
     * Asserts that an action allocates no memory once it has been run repeatedly.
     *
     * @param action action to be run.
     */
    private static void assertNoAllocations(final Runnable action) {
        final var bean = allocationBean();
        for (var i = 0; i < WARM_UP_CALLS; i++) {
            action.run();
        }
        final var before = bean.getCurrentThreadAllocatedBytes();
        for (var i = 0; i < MEASURED_CALLS; i++) {
            action.run();
        }
        final var allocated = bean.getCurrentThreadAllocatedBytes() - before;

        // less than one byte per call, to ignore unrelated allocations of the JVM
        assertTrue(allocated < MEASURED_CALLS, "allocated bytes: " + allocated);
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

    /**
     * Keyframes of one type.
     *
     * @param name      name of the fixture.
     * @param type      type of the values.
     * @param keyframes values of the keyframes.
     * @param results   supplier of result instances.
     * @param state     whole state of a keyframe.
     * @param tolerance tolerance of values.
     * @param <T>       type of the values.
     */
    private record Fixture<T>(String name, KeyframeType<T> type, List<T> keyframes, Supplier<T> results,
                              Function<T, double[]> state, double tolerance) {
        @Override
        public String toString() {
            return name;
        }
    }
}
