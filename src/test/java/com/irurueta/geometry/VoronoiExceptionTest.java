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

import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * Tests for {@link VoronoiException}.
 */
class VoronoiExceptionTest {

    private static final String MESSAGE = "message";

    @Test
    void constructor_whenNoArguments_createsExceptionWithoutMessageNorCause() {
        final var ex = new VoronoiException();

        assertNull(ex.getMessage());
        assertNull(ex.getCause());
    }

    @Test
    void constructor_whenMessage_createsExceptionWithMessage() {
        final var ex = new VoronoiException(MESSAGE);

        assertEquals(MESSAGE, ex.getMessage());
        assertNull(ex.getCause());
    }

    @Test
    void constructor_whenMessageAndCause_createsExceptionWithMessageAndCause() {
        final var cause = new Exception();
        final var ex = new VoronoiException(MESSAGE, cause);

        assertEquals(MESSAGE, ex.getMessage());
        assertSame(cause, ex.getCause());
    }
}
