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

/**
 * Interface implemented by entities (mutable objects holding geometric data) that can be deep copied.
 * <p>
 * Contract:
 * </p>
 * <ul>
 *     <li><b>R1. {@link #copy()}</b> returns a new instance of the same concrete class, with the same state.</li>
 *     <li><b>R2. {@link #copyFrom(Copyable)}</b> replaces the whole state of this instance with a deep copy of the
 *     state of the provided instance.</li>
 *     <li><b>R3. {@link #copyTo(Copyable)}</b> is equivalent to {@code result.copyFrom(this)}.</li>
 *     <li><b>R4. Deep copy.</b> Source and copy share no mutable state (matrices, arrays, lists, other entities).
 *     Immutable values and enums can be shared.</li>
 *     <li><b>R5. Exact copy.</b> Fields are copied directly, including flags and cached values (e.g. normalization
 *     flags, decomposed camera parameters or singular values). Nothing is normalized, decomposed, validated or
 *     recomputed, so there is no loss of precision, extra cost or checked exception. {@code null} fields stay
 *     {@code null}.</li>
 *     <li><b>R6. Nested objects are replaced, not overwritten.</b> {@code copyFrom} assigns new copies of the nested
 *     mutable objects instead of writing into the ones the destination already holds, because those may be shared
 *     with the caller or with other entities.</li>
 *     <li><b>R7. Same concrete class.</b> {@code copyFrom} and {@code copyTo} throw
 *     {@link IllegalArgumentException} when source and destination are not of the same concrete class, and leave the
 *     destination unmodified. Converting between representations is done with the dedicated methods of each class
 *     (e.g. {@code setCoordinates}, {@code fromRotation}, {@code toMetric}).</li>
 *     <li><b>R8. Null and self copy.</b> A {@code null} argument throws {@link NullPointerException}. Copying an
 *     instance into itself has no effect.</li>
 * </ul>
 * <p>
 * Concrete classes also provide a public copy constructor receiving an instance of their own class, which follows
 * the same contract (R4, R5 and R8).
 * </p>
 * <p>
 * Class hierarchies: Java does not allow implementing the same generic interface with two different type arguments,
 * so this interface is implemented once, at the root of each hierarchy (e.g.
 * {@code Transformation2D implements Copyable<Transformation2D>}). Concrete classes override {@link #copy()} with a
 * covariant return type (e.g. {@code AffineTransformation2D copy()}) and implement {@link #copyFrom(Copyable)}. Root
 * classes can implement {@link #copyTo(Copyable)} once as {@code result.copyFrom(this)}. A subclass that adds state
 * to a concrete class must override both {@link #copy()} and {@link #copyFrom(Copyable)}, and
 * {@link #copyFrom(Copyable)} must call {@code super.copyFrom(other)} before copying the new state.
 * </p>
 * <p>
 * Classes outside this library that extend public abstract classes implementing this interface must implement
 * {@link #copy()}, {@link #copyFrom(Copyable)} (and {@link #copyTo(Copyable)} when the root does not provide it)
 * following the contract above: check that the argument is of the same concrete class (throwing
 * {@link IllegalArgumentException} otherwise), copy all fields, including the ones of the parent class by calling
 * {@code super.copyFrom(other)}, and override {@link #copy()} so that it returns an instance of the subclass.
 * </p>
 * <p>
 * Instances of implementing classes are not thread-safe: they are meant to be used from a single thread for
 * performance reasons, so copying an instance while another thread modifies it gives undefined results.
 * </p>
 *
 * @param <T> type of the entity returned and accepted by the copy methods. It is the type of the root of the class
 *            hierarchy.
 */
public interface Copyable<T extends Copyable<T>> {

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same concrete class, with the same state.
     */
    T copy();

    /**
     * Replaces the whole state of this instance with a deep copy of the state of provided instance.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same concrete class as this instance (this
     *                                  instance is left unmodified).
     */
    void copyFrom(T other);

    /**
     * Copies the state of this instance into provided instance. It is equivalent to
     * {@code result.copyFrom(this)}.
     *
     * @param result instance where the copy is stored.
     * @throws NullPointerException     if {@code result} is {@code null}.
     * @throws IllegalArgumentException if {@code result} is not of the same concrete class as this instance
     *                                  ({@code result} is left unmodified).
     */
    void copyTo(T result);
}
