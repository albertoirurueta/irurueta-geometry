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
 * Fitter of {@link com.irurueta.geometry.distortion.ThinPrismFisheyeDistortion}. Parameters are ordered as
 * {@code k1, k2, p1, p2, k3, k4, sx1, sy1}. A point is first mapped to {@code (u, v) = (x, y) atan(r) / r} (the
 * identity at {@code r = 0}), and with {@code t^2 = u^2 + v^2} and
 * {@code s = k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8}, rows are:
 * <pre>
 * x_d - u = u s + 2 p1 u v + p2 (t^2 + 2 u^2) + sx1 t^2
 * y_d - v = v s + p1 (t^2 + 2 v^2) + 2 p2 u v + sy1 t^2
 * </pre>
 * At least 6 points are required: perpendicular equations only give {@code p2 + sx1} and {@code p1 + sy1}, and 6
 * unknowns are left for the radial coefficients.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-linear.html">Distortion estimators: linear fits</a>.
 */
class ThinPrismFisheyeDistortionFitter extends LinearDistortionFitter {

    /**
     * Minimum number of points.
     */
    static final int MIN_POINTS = 6;

    /**
     * Number of parameters.
     */
    private static final int NUM_PARAMS = 8;

    /**
     * Constructor.
     */
    ThinPrismFisheyeDistortionFitter() {
        super(DistortionKind.THIN_PRISM_FISHEYE_DISTORTION, MIN_POINTS);
    }

    @Override
    void fillRows(final double x, final double y, final double dx, final double dy, final double[] rows,
                  final double[] target) {
        final var r = Math.hypot(x, y);
        final var scale = r == 0.0 ? 1.0 : Math.atan(r) / r;
        final var u = x * scale;
        final var v = y * scale;
        final var t2 = u * u + v * v;
        final var t4 = t2 * t2;
        final var t6 = t4 * t2;
        final var t8 = t4 * t4;
        final var uv = u * v;

        // k1, k2, p1, p2, k3, k4, sx1, sy1
        rows[0] = u * t2;
        rows[1] = u * t4;
        rows[2] = 2.0 * uv;
        rows[3] = t2 + 2.0 * u * u;
        rows[4] = u * t6;
        rows[5] = u * t8;
        rows[6] = t2;
        rows[7] = 0.0;

        rows[NUM_PARAMS] = v * t2;
        rows[NUM_PARAMS + 1] = v * t4;
        rows[NUM_PARAMS + 2] = t2 + 2.0 * v * v;
        rows[NUM_PARAMS + 3] = 2.0 * uv;
        rows[NUM_PARAMS + 4] = v * t6;
        rows[NUM_PARAMS + 5] = v * t8;
        rows[NUM_PARAMS + 6] = 0.0;
        rows[NUM_PARAMS + 7] = t2;

        target[0] = dx - u;
        target[1] = dy - v;
    }
}
