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
 * Raised when a Voronoi diagram cannot be built.
 * <p>
 * Construction fails when the input is invalid or degenerate, for instance when fewer than 2 distinct sites are
 * provided, when any site is a point at infinity, or when any site has non-finite coordinates (NaN or infinite).
 * </p>
 * <p>
 * See <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/voronoi-diagrams.html">
 * the Voronoi diagrams documentation</a> for further details.
 * </p>
 */
public class VoronoiException extends GeometryException {

    /**
     * Serial version UID for serialization.
     */
    private static final long serialVersionUID = 1L;

    /**
     * Constructor.
     */
    public VoronoiException() {
        super();
    }

    /**
     * Constructor with String containing message.
     *
     * @param message Message indicating the cause of the exception.
     */
    public VoronoiException(final String message) {
        super(message);
    }

    /**
     * Constructor with message and cause.
     *
     * @param message Message describing the cause of the exception.
     * @param cause   Instance containing the cause of the exception.
     */
    public VoronoiException(final String message, final Throwable cause) {
        super(message, cause);
    }
}
