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

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

/**
 * Tests for {@link DegenerateQuadricException}.
 */
class DegenerateQuadricExceptionTest {

    /**
     * Message used to build exceptions.
     */
    private static final String MESSAGE = "message";

    /**
     * Tests that the default constructor builds a geometry exception without message nor cause.
     */
    @Test
    void constructor_whenNoArguments_hasNoMessageNorCause() {
        final var ex = new DegenerateQuadricException();

        assertInstanceOf(GeometryException.class, ex);
        assertNull(ex.getMessage());
        assertNull(ex.getCause());
    }

    /**
     * Tests that the message constructor keeps the provided message.
     */
    @Test
    void constructor_whenMessage_keepsMessage() {
        final var ex = new DegenerateQuadricException(MESSAGE);

        assertSame(MESSAGE, ex.getMessage());
        assertNull(ex.getCause());
    }

    /**
     * Tests that the cause constructor keeps the provided cause.
     */
    @Test
    void constructor_whenCause_keepsCause() {
        final var cause = new Exception();
        final var ex = new DegenerateQuadricException(cause);

        assertSame(cause, ex.getCause());
    }

    /**
     * Tests that the message and cause constructor keeps both the provided message and cause.
     */
    @Test
    void constructor_whenMessageAndCause_keepsMessageAndCause() {
        final var cause = new Exception();
        final var ex = new DegenerateQuadricException(MESSAGE, cause);

        assertSame(MESSAGE, ex.getMessage());
        assertSame(cause, ex.getCause());
    }
}
