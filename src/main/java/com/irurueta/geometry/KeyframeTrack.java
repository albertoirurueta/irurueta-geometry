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

import com.irurueta.numerical.interpolation.BezierKeyframeInterpolator;
import com.irurueta.numerical.interpolation.HermiteKeyframeInterpolator;
import com.irurueta.numerical.interpolation.KeyframeInterpolator;
import com.irurueta.numerical.interpolation.LinearKeyframeInterpolator;
import com.irurueta.numerical.interpolation.SlerpKeyframeInterpolator;
import com.irurueta.numerical.interpolation.StepKeyframeInterpolator;

import java.util.List;

/**
 * Keyframes of an animated value, such as a point, a rotation, a transformation or a camera, which are evaluated at
 * any time using an {@link Evaluator}.
 * <p>
 * A track has one of four modes:
 * <ul>
 * <li>step: each value is held until the next keyframe.</li>
 * <li>linear: components are interpolated linearly between keyframes, and rotations spherically (slerp) through the
 * shortest path.</li>
 * <li>cubic Hermite: components follow the cubic spline given by the values and tangents of the keyframes.</li>
 * <li>cubic B&eacute;zier: components follow the B&eacute;zier curve given by the values of the keyframes and two
 * control points per segment.</li>
 * </ul>
 * The modes are the ones of the keyframe interpolators of {@code irurueta-numerical}. In the cubic modes, rotations
 * are interpolated component by component and then normalized. If a curve gives a rotation that cannot be normalized
 * (its norm is zero or not finite), the rotation of the keyframe starting the segment is used.
 * <p>
 * Before the first keyframe the first value is held, and after the last keyframe the last one is held, also for
 * infinite times. A track with a single keyframe has the same value at any time.
 * <p>
 * Interpolated values that a result cannot receive because they are outside the valid range of its model (only
 * possible for the distortion types, in the cubic modes) make the evaluation fail, as described in
 * {@link KeyframeType#distortion}.
 * <p>
 * Tangents and control points are packed arrays using the component order of the {@link KeyframeType} of the track.
 * Tangents are derivatives per unit of time, as in glTF.
 * <p>
 * The components of values, tangents and control points must be finite.
 * <p>
 * A quaternion and its negation are the same rotation. To follow the shortest path, when a track is created a
 * keyframe whose rotation has a negative dot product with the one of the previous keyframe is negated, together with
 * its tangents and the values of its adjacent control points. Therefore tangents and control points must be given for
 * the signs of the keyframes as provided. This differs from glTF, which interpolates the components as given, only in
 * cubic tracks having such consecutive keyframes.
 * <p>
 * The mode and the keyframes of a track can be obtained with its getters, which return copies. A track created with
 * the arrays returned by them, and having the same type and mode, gives the same values.
 * <p>
 * All keyframes are copied when a track is created, hence later changes to the provided values, lists or arrays have
 * no effect. Instances are immutable and can be shared by any number of threads. To evaluate a track, each thread
 * must use its own evaluator, obtained from {@link #createEvaluator()}.
 *
 * @param <T> type of the values.
 */
public final class KeyframeTrack<T> {

    /**
     * Message of the exception thrown for null arguments.
     */
    private static final String ARGUMENTS_MUST_NOT_BE_NULL = "arguments must not be null";

    /**
     * Type of the values.
     */
    private final KeyframeType<T> type;

    /**
     * Mode of the track.
     */
    private final KeyframeTrackMode mode;

    /**
     * Times of the keyframes.
     */
    private final double[] times;

    /**
     * Components of all the keyframes, with their rotation signs aligned.
     */
    private final double[] values;

    /**
     * Interpolator of the components of the keyframes.
     */
    private final KeyframeInterpolator interpolator;

    /**
     * Incoming tangents, with their rotation signs aligned. Null unless the track is cubic Hermite.
     */
    private final double[] inTangents;

    /**
     * Outgoing tangents, with their rotation signs aligned. Null unless the track is cubic Hermite.
     */
    private final double[] outTangents;

    /**
     * Times of the start control points. Null unless the track is cubic B&eacute;zier.
     */
    private final double[] startControlTimes;

    /**
     * Values of the start control points, with their rotation signs aligned. Null unless the track is cubic
     * B&eacute;zier.
     */
    private final double[] startControlValues;

    /**
     * Times of the end control points. Null unless the track is cubic B&eacute;zier.
     */
    private final double[] endControlTimes;

    /**
     * Values of the end control points, with their rotation signs aligned. Null unless the track is cubic
     * B&eacute;zier.
     */
    private final double[] endControlValues;

    /**
     * Creates a track.
     *
     * @param type               type of the values.
     * @param mode               mode of the track.
     * @param times              times of the keyframes, owned by this instance.
     * @param values             components of the keyframes, owned by this instance.
     * @param interpolator       interpolator of the components.
     * @param inTangents         incoming tangents, owned by this instance, or null.
     * @param outTangents        outgoing tangents, owned by this instance, or null.
     * @param startControlTimes  times of the start control points, owned by this instance, or null.
     * @param startControlValues values of the start control points, owned by this instance, or null.
     * @param endControlTimes    times of the end control points, owned by this instance, or null.
     * @param endControlValues   values of the end control points, owned by this instance, or null.
     */
    private KeyframeTrack(
            final KeyframeType<T> type, final KeyframeTrackMode mode, final double[] times, final double[] values,
            final KeyframeInterpolator interpolator, final double[] inTangents, final double[] outTangents,
            final double[] startControlTimes, final double[] startControlValues,
            final double[] endControlTimes, final double[] endControlValues) {
        this.type = type;
        this.mode = mode;
        this.times = times;
        this.values = values;
        this.interpolator = interpolator;
        this.inTangents = inTangents;
        this.outTangents = outTangents;
        this.startControlTimes = startControlTimes;
        this.startControlValues = startControlValues;
        this.endControlTimes = endControlTimes;
        this.endControlValues = endControlValues;
    }

    /**
     * Creates a step track.
     *
     * @param <T>    type of the values.
     * @param type   type of the values.
     * @param times  times of the keyframes, which must be finite and strictly increasing.
     * @param values values of the keyframes.
     * @return the track.
     * @throws IllegalArgumentException if any argument or value is null, if there are no keyframes, if the number of
     *                                  values differs from the number of times, if times are not valid or if any value
     *                                  cannot be interpolated.
     */
    public static <T> KeyframeTrack<T> step(final KeyframeType<T> type, final double[] times, final List<T> values) {
        return createStep(type, copyTimes(type, times), pack(type, times, values));
    }

    /**
     * Creates a step track from packed values.
     *
     * @param <T>    type of the values.
     * @param type   type of the values.
     * @param times  times of the keyframes, which must be finite and strictly increasing.
     * @param values components of all the keyframes, one keyframe after another.
     * @return the track.
     * @throws IllegalArgumentException if any argument is null, if there are no keyframes, if values has a wrong
     *                                  length, if times are not valid or if any value cannot be interpolated.
     */
    public static <T> KeyframeTrack<T> step(final KeyframeType<T> type, final double[] times, final double[] values) {
        return createStep(type, copyTimes(type, times), copyValues(type, times, values));
    }

    /**
     * Creates a linear track.
     *
     * @param <T>    type of the values.
     * @param type   type of the values.
     * @param times  times of the keyframes, which must be finite and strictly increasing.
     * @param values values of the keyframes.
     * @return the track.
     * @throws IllegalArgumentException if any argument or value is null, if there are no keyframes, if the number of
     *                                  values differs from the number of times, if times are not valid or if any value
     *                                  cannot be interpolated.
     */
    public static <T> KeyframeTrack<T> linear(final KeyframeType<T> type, final double[] times, final List<T> values) {
        return createLinear(type, copyTimes(type, times), pack(type, times, values));
    }

    /**
     * Creates a linear track from packed values.
     *
     * @param <T>    type of the values.
     * @param type   type of the values.
     * @param times  times of the keyframes, which must be finite and strictly increasing.
     * @param values components of all the keyframes, one keyframe after another.
     * @return the track.
     * @throws IllegalArgumentException if any argument is null, if there are no keyframes, if values has a wrong
     *                                  length, if times are not valid or if any value cannot be interpolated.
     */
    public static <T> KeyframeTrack<T> linear(final KeyframeType<T> type, final double[] times,
                                              final double[] values) {
        return createLinear(type, copyTimes(type, times), copyValues(type, times, values));
    }

    /**
     * Creates a cubic Hermite track.
     *
     * @param <T>         type of the values.
     * @param type        type of the values.
     * @param times       times of the keyframes, which must be finite and strictly increasing.
     * @param values      values of the keyframes.
     * @param inTangents  incoming tangents, one per keyframe and component, per unit of time, which must be finite.
     * @param outTangents outgoing tangents, one per keyframe and component, per unit of time, which must be finite.
     * @return the track.
     * @throws IllegalArgumentException if any argument or value is null, if there are no keyframes, if the number of
     *                                  values differs from the number of times, if tangents have a wrong length or
     *                                  are not finite, if times are not valid or if any value cannot be interpolated.
     */
    public static <T> KeyframeTrack<T> hermite(final KeyframeType<T> type, final double[] times, final List<T> values,
                                               final double[] inTangents, final double[] outTangents) {
        return createHermite(type, copyTimes(type, times), pack(type, times, values), inTangents, outTangents);
    }

    /**
     * Creates a cubic Hermite track from packed values.
     *
     * @param <T>         type of the values.
     * @param type        type of the values.
     * @param times       times of the keyframes, which must be finite and strictly increasing.
     * @param values      components of all the keyframes, one keyframe after another.
     * @param inTangents  incoming tangents, one per keyframe and component, per unit of time, which must be finite.
     * @param outTangents outgoing tangents, one per keyframe and component, per unit of time, which must be finite.
     * @return the track.
     * @throws IllegalArgumentException if any argument is null, if there are no keyframes, if values or tangents have
     *                                  a wrong length, if tangents are not finite, if times are not valid or if any
     *                                  value cannot be interpolated.
     */
    public static <T> KeyframeTrack<T> hermite(final KeyframeType<T> type, final double[] times, final double[] values,
                                               final double[] inTangents, final double[] outTangents) {
        return createHermite(type, copyTimes(type, times), copyValues(type, times, values), inTangents, outTangents);
    }

    /**
     * Creates a cubic B&eacute;zier track.
     * <p>
     * Each segment between two keyframes has a start and an end control point. Their values are given per component.
     * Their times are either shared by all the components (one per segment) or given per component.
     *
     * @param <T>                type of the values.
     * @param type               type of the values.
     * @param times              times of the keyframes, which must be finite and strictly increasing.
     * @param values             values of the keyframes.
     * @param startControlTimes  times of the start control points, which must be finite.
     * @param startControlValues values of the start control points, one per segment and component,
     *                           which must be finite.
     * @param endControlTimes    times of the end control points, which must be finite.
     * @param endControlValues   values of the end control points, one per segment and component, which must be finite.
     * @return the track.
     * @throws IllegalArgumentException if any argument or value is null, if there are no keyframes, if the number of
     *                                  values differs from the number of times, if control points have a wrong
     *                                  length or are not finite, if times are not valid or if any value cannot be
     *                                  interpolated.
     */
    public static <T> KeyframeTrack<T> bezier(
            final KeyframeType<T> type, final double[] times, final List<T> values,
            final double[] startControlTimes, final double[] startControlValues,
            final double[] endControlTimes, final double[] endControlValues) {
        return createBezier(type, copyTimes(type, times), pack(type, times, values), startControlTimes,
                startControlValues, endControlTimes, endControlValues);
    }

    /**
     * Creates a cubic B&eacute;zier track from packed values.
     * <p>
     * Each segment between two keyframes has a start and an end control point. Their values are given per component.
     * Their times are either shared by all the components (one per segment) or given per component.
     *
     * @param <T>                type of the values.
     * @param type               type of the values.
     * @param times              times of the keyframes, which must be finite and strictly increasing.
     * @param values             components of all the keyframes, one keyframe after another.
     * @param startControlTimes  times of the start control points, which must be finite.
     * @param startControlValues values of the start control points, one per segment and component,
     *                           which must be finite.
     * @param endControlTimes    times of the end control points, which must be finite.
     * @param endControlValues   values of the end control points, one per segment and component, which must be finite.
     * @return the track.
     * @throws IllegalArgumentException if any argument is null, if there are no keyframes, if values or control points
     *                                  have a wrong length, if control points are not finite, if times are not valid
     *                                  or if any value cannot be interpolated.
     */
    public static <T> KeyframeTrack<T> bezier(
            final KeyframeType<T> type, final double[] times, final double[] values,
            final double[] startControlTimes, final double[] startControlValues,
            final double[] endControlTimes, final double[] endControlValues) {
        return createBezier(type, copyTimes(type, times), copyValues(type, times, values), startControlTimes,
                startControlValues, endControlTimes, endControlValues);
    }

    /**
     * Gets the type of the values.
     *
     * @return the type.
     */
    public KeyframeType<T> getType() {
        return type;
    }

    /**
     * Gets the number of keyframes.
     *
     * @return the number of keyframes.
     */
    public int getNumberOfKeyframes() {
        return times.length;
    }

    /**
     * Gets the time of the first keyframe.
     *
     * @return the time of the first keyframe.
     */
    public double getFirstTime() {
        return times[0];
    }

    /**
     * Gets the time of the last keyframe.
     *
     * @return the time of the last keyframe.
     */
    public double getLastTime() {
        return times[times.length - 1];
    }

    /**
     * Gets the mode of the track.
     *
     * @return the mode.
     */
    public KeyframeTrackMode getMode() {
        return mode;
    }

    /**
     * Gets a copy of the times of the keyframes.
     * <p>
     * The array has one time per keyframe, in increasing order.
     *
     * @return a copy of the times.
     */
    public double[] getTimes() {
        return times.clone();
    }

    /**
     * Gets a copy of the components of the keyframes.
     * <p>
     * The array has one value per keyframe and component, one keyframe after another, using the component
     * order of the {@link KeyframeType} of the track.
     * Rotations are returned with their signs aligned, that is, as they are evaluated and not necessarily as they
     * were given.
     * Quaternions are not normalized.
     *
     * @return a copy of the values.
     */
    public double[] getValues() {
        return values.clone();
    }

    /**
     * Gets a copy of the incoming tangents, per unit of time.
     * <p>
     * The array has one tangent per keyframe and component, one keyframe after another, using the component
     * order of the {@link KeyframeType} of the track.
     * Rotations are returned with their signs aligned, that is, as they are evaluated and not necessarily as they
     * were given.
     *
     * @return a copy of the incoming tangents, or null if the track is not cubic Hermite.
     */
    public double[] getInTangents() {
        return copyOrNull(inTangents);
    }

    /**
     * Gets a copy of the outgoing tangents, per unit of time.
     * <p>
     * The array has one tangent per keyframe and component, one keyframe after another, using the component
     * order of the {@link KeyframeType} of the track.
     * Rotations are returned with their signs aligned, that is, as they are evaluated and not necessarily as they
     * were given.
     *
     * @return a copy of the outgoing tangents, or null if the track is not cubic Hermite.
     */
    public double[] getOutTangents() {
        return copyOrNull(outTangents);
    }

    /**
     * Gets a copy of the times of the start control points.
     * <p>
     * The array has either one time per segment, shared by all the components, or one time per segment and
     * component, one segment after another and using the component order of the {@link KeyframeType} of the
     * track. It is returned as it was given: times are not clamped to their segment. It is empty if the track
     * has a single keyframe.
     *
     * @return a copy of the times, or null if the track is not cubic B&eacute;zier.
     */
    public double[] getStartControlTimes() {
        return copyOrNull(startControlTimes);
    }

    /**
     * Gets a copy of the values of the start control points.
     * <p>
     * The array has one value per segment and component, one segment after another, using the component order
     * of the {@link KeyframeType} of the track. It is empty if the track has a single keyframe.
     * Rotations are returned with their signs aligned, that is, as they are evaluated and not necessarily as they
     * were given.
     *
     * @return a copy of the values, or null if the track is not cubic B&eacute;zier.
     */
    public double[] getStartControlValues() {
        return copyOrNull(startControlValues);
    }

    /**
     * Gets a copy of the times of the end control points.
     * <p>
     * The array has either one time per segment, shared by all the components, or one time per segment and
     * component, one segment after another and using the component order of the {@link KeyframeType} of the
     * track. It is returned as it was given: times are not clamped to their segment. It is empty if the track
     * has a single keyframe.
     *
     * @return a copy of the times, or null if the track is not cubic B&eacute;zier.
     */
    public double[] getEndControlTimes() {
        return copyOrNull(endControlTimes);
    }

    /**
     * Gets a copy of the values of the end control points.
     * <p>
     * The array has one value per segment and component, one segment after another, using the component order
     * of the {@link KeyframeType} of the track. It is empty if the track has a single keyframe.
     * Rotations are returned with their signs aligned, that is, as they are evaluated and not necessarily as they
     * were given.
     *
     * @return a copy of the values, or null if the track is not cubic B&eacute;zier.
     */
    public double[] getEndControlValues() {
        return copyOrNull(endControlValues);
    }

    /**
     * Creates an evaluator of this track, which must be used by a single thread.
     *
     * @return a new evaluator.
     */
    public Evaluator<T> createEvaluator() {
        return new Evaluator<>(this);
    }

    /**
     * Checks the type and times, and copies the latter.
     *
     * @param type  type of the values.
     * @param times times of the keyframes.
     * @return a copy of the times.
     * @throws IllegalArgumentException if any argument is null or there are no times.
     */
    private static double[] copyTimes(final KeyframeType<?> type, final double[] times) {
        checkNotNull(type);
        checkNotNull(times);
        if (times.length == 0) {
            throw new IllegalArgumentException("at least one keyframe is required");
        }
        return times.clone();
    }

    /**
     * Stores the components of a list of values into a new array.
     *
     * @param <T>    type of the values.
     * @param type   type of the values, already checked.
     * @param times  times of the keyframes, already checked.
     * @param values values of the keyframes.
     * @return the components.
     * @throws IllegalArgumentException if values or any of them is null or not valid, or their number is wrong.
     */
    private static <T> double[] pack(final KeyframeType<T> type, final double[] times, final List<T> values) {
        // type and times are checked by copyTimes, which is evaluated before this method
        checkNotNull(values);
        if (values.size() != times.length) {
            throw new IllegalArgumentException("there must be one value per time");
        }

        final var components = type.getNumberOfComponents();
        final var length = (long) times.length * components;
        if (length > Integer.MAX_VALUE) {
            throw new IllegalArgumentException("too many components");
        }

        final var result = new double[(int) length];
        var offset = 0;
        for (final var value : values) {
            type.read(value, result, offset);
            type.check(result, offset);
            offset += components;
        }
        return result;
    }

    /**
     * Checks packed values and copies them.
     *
     * @param type   type of the values, already checked.
     * @param times  times of the keyframes, already checked.
     * @param values components of the keyframes.
     * @return a copy of the components.
     * @throws IllegalArgumentException if values is null, has a wrong length or contains invalid values.
     */
    private static double[] copyValues(final KeyframeType<?> type, final double[] times, final double[] values) {
        final var components = type.getNumberOfComponents();
        final var result = copy(values, (long) times.length * components);
        for (var offset = 0; offset < result.length; offset += components) {
            type.check(result, offset);
        }
        return result;
    }

    /**
     * Copies an array having an expected length.
     *
     * @param array    array to be copied.
     * @param expected expected length, computed as a long so that it cannot overflow.
     * @return the copy.
     * @throws IllegalArgumentException if the array is null or has a different length.
     */
    private static double[] copy(final double[] array, final long expected) {
        checkNotNull(array);
        if (array.length != expected) {
            throw new IllegalArgumentException("array must have length " + expected);
        }
        return array.clone();
    }

    /**
     * Copies an array which might not exist.
     *
     * @param array array to be copied, or null.
     * @return the copy, or null.
     */
    private static double[] copyOrNull(final double[] array) {
        return array == null ? null : array.clone();
    }

    /**
     * Copies tangents or control points, which {@link KeyframeType#check} does not cover, checking that they are
     * finite.
     *
     * @param array    array to be copied.
     * @param expected expected length, computed as a long so that it cannot overflow.
     * @return the copy.
     * @throws IllegalArgumentException if the array is null, has a different length or has components that are not
     *                                  finite.
     */
    private static double[] copyFinite(final double[] array, final long expected) {
        final var result = copy(array, expected);
        for (final var value : result) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("tangents and control points must be finite");
            }
        }
        return result;
    }

    /**
     * Checks that an argument is not null.
     *
     * @param argument argument to be checked.
     * @throws IllegalArgumentException if it is null.
     */
    private static void checkNotNull(final Object argument) {
        if (argument == null) {
            throw new IllegalArgumentException(ARGUMENTS_MUST_NOT_BE_NULL);
        }
    }

    /**
     * Creates a step track from checked and copied arrays.
     *
     * @param <T>    type of the values.
     * @param type   type of the values.
     * @param times  times of the keyframes.
     * @param values components of the keyframes.
     * @return the track.
     */
    private static <T> KeyframeTrack<T> createStep(final KeyframeType<T> type, final double[] times,
                                                   final double[] values) {
        alignSigns(type, values, null, null, null, null);
        final var interpolator = new StepKeyframeInterpolator(times, values, type.getNumberOfComponents());
        return new KeyframeTrack<>(type, KeyframeTrackMode.STEP, times, values, interpolator, null, null, null, null,
                null, null);
    }

    /**
     * Creates a linear track from checked and copied arrays.
     *
     * @param <T>    type of the values.
     * @param type   type of the values.
     * @param times  times of the keyframes.
     * @param values components of the keyframes.
     * @return the track.
     */
    private static <T> KeyframeTrack<T> createLinear(final KeyframeType<T> type, final double[] times,
                                                     final double[] values) {
        alignSigns(type, values, null, null, null, null);
        final var components = type.getNumberOfComponents();
        final var position = type.getRotationPosition();
        final KeyframeInterpolator interpolator = position >= 0
                ? new SlerpKeyframeInterpolator(times, values, components, position)
                : new LinearKeyframeInterpolator(times, values, components);
        return new KeyframeTrack<>(type, KeyframeTrackMode.LINEAR, times, values, interpolator, null, null, null, null,
                null, null);
    }

    /**
     * Creates a cubic Hermite track.
     *
     * @param <T>         type of the values.
     * @param type        type of the values.
     * @param times       copied times of the keyframes.
     * @param values      copied components of the keyframes.
     * @param inTangents  incoming tangents.
     * @param outTangents outgoing tangents.
     * @return the track.
     * @throws IllegalArgumentException if tangents are null, have a wrong length or are not finite.
     */
    private static <T> KeyframeTrack<T> createHermite(
            final KeyframeType<T> type, final double[] times, final double[] values, final double[] inTangents,
            final double[] outTangents) {
        final var in = copyFinite(inTangents, values.length);
        final var out = copyFinite(outTangents, values.length);
        alignSigns(type, values, in, out, null, null);
        final var interpolator = new HermiteKeyframeInterpolator(times, values, in, out,
                type.getNumberOfComponents());
        return new KeyframeTrack<>(type, KeyframeTrackMode.HERMITE, times, values, interpolator, in, out, null, null,
                null, null);
    }

    /**
     * Creates a cubic B&eacute;zier track.
     *
     * @param <T>                type of the values.
     * @param type               type of the values.
     * @param times              copied times of the keyframes.
     * @param values             copied components of the keyframes.
     * @param startControlTimes  times of the start control points.
     * @param startControlValues values of the start control points.
     * @param endControlTimes    times of the end control points.
     * @param endControlValues   values of the end control points.
     * @return the track.
     * @throws IllegalArgumentException if control points are null, have a wrong length or are not finite.
     */
    private static <T> KeyframeTrack<T> createBezier(
            final KeyframeType<T> type, final double[] times, final double[] values,
            final double[] startControlTimes, final double[] startControlValues,
            final double[] endControlTimes, final double[] endControlValues) {
        final var segments = times.length - 1;
        final var perComponent = (long) segments * type.getNumberOfComponents();
        final var startValues = copyFinite(startControlValues, perComponent);
        final var endValues = copyFinite(endControlValues, perComponent);
        checkNotNull(startControlTimes);
        final var startTimes = copyFinite(startControlTimes,
                startControlTimes.length == segments ? segments : perComponent);
        final var endTimes = copyFinite(endControlTimes, startTimes.length);

        alignSigns(type, values, null, null, startValues, endValues);
        final var interpolator = new BezierKeyframeInterpolator(times, values, startTimes, startValues, endTimes,
                endValues, type.getNumberOfComponents());
        return new KeyframeTrack<>(type, KeyframeTrackMode.BEZIER, times, values, interpolator, null, null, startTimes,
                startValues, endTimes, endValues);
    }

    /**
     * Negates the rotation of each keyframe having a negative dot product with the previous one, together with its
     * tangents and the values of its adjacent control points.
     *
     * @param type               type of the values.
     * @param values             components of the keyframes.
     * @param inTangents         incoming tangents, or null.
     * @param outTangents        outgoing tangents, or null.
     * @param startControlValues values of the start control points, or null.
     * @param endControlValues   values of the end control points, or null.
     */
    private static void alignSigns(
            final KeyframeType<?> type, final double[] values, final double[] inTangents, final double[] outTangents,
            final double[] startControlValues, final double[] endControlValues) {
        final var position = type.getRotationPosition();
        if (position < 0) {
            return;
        }

        final var components = type.getNumberOfComponents();
        for (var offset = components + position; offset < values.length; offset += components) {
            var dot = 0.0;
            for (var i = 0; i < Quaternion.N_PARAMS; i++) {
                dot += values[offset + i] * values[offset - components + i];
            }
            if (dot < 0.0) {
                negate(values, offset);
                negate(inTangents, offset);
                negate(outTangents, offset);
                // the segment starting at this keyframe, which the last one does not have
                negate(startControlValues, offset);
                // the segment ending at this keyframe
                negate(endControlValues, offset - components);
            }
        }
    }

    /**
     * Negates the quaternion stored at a position of an array, if the array exists and reaches that position.
     *
     * @param array  array, or null.
     * @param offset position of the quaternion.
     */
    private static void negate(final double[] array, final int offset) {
        if (array != null && offset < array.length) {
            for (var i = offset; i < offset + Quaternion.N_PARAMS; i++) {
                array[i] = -array[i];
            }
        }
    }

    /**
     * Replaces the rotation of interpolated components, if any, by a unit quaternion. If it cannot be normalized, the
     * rotation of the keyframe starting the segment is used.
     *
     * @param segment segment containing the evaluated time.
     * @param buffer  interpolated components.
     */
    private void normalizeRotation(final int segment, final double[] buffer) {
        final var position = type.getRotationPosition();
        if (position < 0) {
            return;
        }

        final var start = segment * type.getNumberOfComponents() + position;
        var norm = norm(buffer, position);
        if (!(norm > 0.0 && norm < Double.POSITIVE_INFINITY)) {
            System.arraycopy(values, start, buffer, position, Quaternion.N_PARAMS);
            norm = norm(buffer, position);
        }
        for (var i = position; i < position + Quaternion.N_PARAMS; i++) {
            buffer[i] /= norm;
        }
    }

    /**
     * Computes the norm of a quaternion stored in an array.
     *
     * @param array  array containing the quaternion.
     * @param offset position of the quaternion.
     * @return the norm.
     */
    private static double norm(final double[] array, final int offset) {
        var sum = 0.0;
        for (var i = offset; i < offset + Quaternion.N_PARAMS; i++) {
            sum += array[i] * array[i];
        }
        return Math.sqrt(sum);
    }

    /**
     * Evaluates a track at any time. It has its own buffer and remembers the last segment that was evaluated, which
     * makes evaluations at consecutive times faster but does not change their results.
     * <p>
     * Instances are not thread-safe: each thread must use its own evaluator and its own result instances.
     *
     * @param <T> type of the values.
     */
    public static final class Evaluator<T> {

        /**
         * Evaluated track.
         */
        private final KeyframeTrack<T> track;

        /**
         * Components of the last evaluated value.
         */
        private final double[] buffer;

        /**
         * Last evaluated segment.
         */
        private int segment;

        /**
         * Creates an evaluator.
         *
         * @param track track to be evaluated.
         */
        private Evaluator(final KeyframeTrack<T> track) {
            this.track = track;
            buffer = new double[track.type.getNumberOfComponents()];
        }

        /**
         * Evaluates the track at a given time, storing the value into an instance that can be reused in following
         * calls. No objects are created after the first call with a result, except for the distortions described in
         * {@link KeyframeType#distortion}.
         * <p>
         * The result is written in place: in particular, the rotation and the translation array of a transformation,
         * and the camera and the distortion of a distorted camera, are modified, so they must not be shared with other
         * objects. Keyframes are copied when the track is created, hence they are never affected.
         *
         * @param time   time. Before the first keyframe or after the last one, their values are used.
         * @param result instance where the value is stored.
         * @throws IllegalArgumentException if time is NaN, if result is null or cannot receive the value (a vector
         *                                  with a wrong length, a metric transformation in a euclidean track or a
         *                                  distortion of another model), or if the interpolated value is not valid
         *                                  for the model of a distortion. The result is not modified.
         */
        public void evaluate(final double time, final T result) {
            // the interpolator rejects NaN times, and the type rejects invalid results before writing them
            segment = track.interpolator.interpolate(time, segment, buffer, 0);
            track.normalizeRotation(segment, buffer);
            track.type.write(buffer, 0, result);
        }
    }
}
