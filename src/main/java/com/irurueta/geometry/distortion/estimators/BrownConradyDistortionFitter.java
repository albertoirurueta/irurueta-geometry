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
 * Fitter of {@link com.irurueta.geometry.distortion.BrownConradyDistortion}. Parameters are ordered as
 * {@code k1, k2, p1, p2, k3}. With {@code r^2 = x^2 + y^2}, rows are:
 * <pre>
 * x: [x r^2, x r^4, 2 x y, r^2 + 2 x^2, x r^6]   target: x_d - x
 * y: [y r^2, y r^4, r^2 + 2 y^2, 2 x y, y r^6]   target: y_d - y
 * </pre>
 * At least 3 points are required, because radial coefficients only appear in the component of the equations along
 * the radius.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-linear.html">Distortion estimators: linear fits</a>.
 */
class BrownConradyDistortionFitter extends LinearDistortionFitter {

    /**
     * Minimum number of points.
     */
    static final int MIN_POINTS = 3;

    /**
     * Number of parameters.
     */
    private static final int NUM_PARAMS = 5;

    /**
     * Constructor.
     */
    BrownConradyDistortionFitter() {
        super(DistortionKind.BROWN_CONRADY_DISTORTION, MIN_POINTS);
    }

    @Override
    void fillRows(final double x, final double y, final double dx, final double dy, final double[] rows,
                  final double[] target) {
        final var r2 = x * x + y * y;
        final var r4 = r2 * r2;
        final var r6 = r4 * r2;
        final var xy = x * y;

        rows[0] = x * r2;
        rows[1] = x * r4;
        rows[2] = 2.0 * xy;
        rows[3] = r2 + 2.0 * x * x;
        rows[4] = x * r6;

        rows[NUM_PARAMS] = y * r2;
        rows[NUM_PARAMS + 1] = y * r4;
        rows[NUM_PARAMS + 2] = r2 + 2.0 * y * y;
        rows[NUM_PARAMS + 3] = 2.0 * xy;
        rows[NUM_PARAMS + 4] = y * r6;

        target[0] = dx - x;
        target[1] = dy - y;
    }
}
