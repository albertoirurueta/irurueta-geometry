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
package com.irurueta.geometry.distortion.estimators;

import com.irurueta.geometry.distortion.DistortionKind;

/**
 * Fitter of {@link com.irurueta.geometry.distortion.DivisionDistortion}, whose only parameter is {@code lambda}.
 * An undistorted point is {@code (x_u, y_u) = (x_d, y_d) / (1 + lambda r_d^2)}, where {@code r_d} is the distance of
 * the distorted point to the origin, so each coordinate gives the equation:
 * <pre>
 * x: [x_u r_d^2]   target: x_d - x_u
 * y: [y_u r_d^2]   target: y_d - y_u
 * </pre>
 * Note that this fitter minimises this algebraic residual and not the distance between distorted points. At least
 * 1 point is required.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-linear.html">Distortion estimators: linear fits</a>.
 */
class DivisionDistortionFitter extends LinearDistortionFitter {

    /**
     * Minimum number of points.
     */
    static final int MIN_POINTS = 1;

    /**
     * Constructor.
     */
    DivisionDistortionFitter() {
        super(DistortionKind.DIVISION_DISTORTION, MIN_POINTS);
    }

    @Override
    void fillRows(final double x, final double y, final double dx, final double dy, final double[] rows,
                  final double[] target) {
        final var rd2 = dx * dx + dy * dy;
        rows[0] = x * rd2;
        rows[1] = y * rd2;
        target[0] = dx - x;
        target[1] = dy - y;
    }
}
