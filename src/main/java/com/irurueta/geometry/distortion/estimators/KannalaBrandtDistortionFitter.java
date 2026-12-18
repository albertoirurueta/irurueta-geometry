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
 * Fitter of {@link com.irurueta.geometry.distortion.KannalaBrandtDistortion}. Parameters are ordered as
 * {@code k1, k2, k3, k4}. A point is first mapped to {@code (u, v) = (x, y) atan(r) / r} (the identity at
 * {@code r = 0}), and with {@code t^2 = u^2 + v^2} rows are:
 * <pre>
 * x: [u t^2, u t^4, u t^6, u t^8]   target: x_d - u
 * y: [v t^2, v t^4, v t^6, v t^8]   target: y_d - v
 * </pre>
 * At least 4 points are required.
 * <p>
 * Instances of this class are not thread-safe: they are meant to be configured and executed from a single thread
 * for performance reasons.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators-linear.html">Distortion estimators: linear fits</a>.
 */
class KannalaBrandtDistortionFitter extends LinearDistortionFitter {

    /**
     * Minimum number of points.
     */
    static final int MIN_POINTS = 4;

    /**
     * Number of parameters.
     */
    private static final int NUM_PARAMS = 4;

    /**
     * Constructor.
     */
    KannalaBrandtDistortionFitter() {
        super(DistortionKind.KANNALA_BRANDT_DISTORTION, MIN_POINTS);
    }

    @Override
    void fillRows(final double x, final double y, final double dx, final double dy, final double[] rows,
                  final double[] target) {
        final var r = Math.hypot(x, y);
        final var scale = r == 0.0 ? 1.0 : Math.atan(r) / r;
        final var u = x * scale;
        final var v = y * scale;
        final var t2 = u * u + v * v;

        var power = 1.0;
        for (var j = 0; j < NUM_PARAMS; j++) {
            power *= t2;
            rows[j] = u * power;
            rows[NUM_PARAMS + j] = v * power;
        }

        target[0] = dx - u;
        target[1] = dy - v;
    }
}
