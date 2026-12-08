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
package com.irurueta.geometry.estimators;

import com.irurueta.geometry.CoincidentLinesException;
import com.irurueta.geometry.Line2D;

/**
 * Package-private helper containing code shared by estimators based on 2D line correspondences.
 */
final class LineEstimationHelper {

    /**
     * Utility class, not meant to be instantiated.
     */
    private LineEstimationHelper() {
    }

    /**
     * Normalizes the parameters of provided line so that its normal vector
     * (a, b) has unit norm, without modifying provided line.
     *
     * @param line line to be normalized.
     * @return array containing normalized parameters a, b and c.
     * @throws CoincidentLinesException if line is located at infinity, and
     *                                  hence it has no defined normal.
     */
    static double[] normalizedParameters(final Line2D line) throws CoincidentLinesException {
        final var a = line.getA();
        final var b = line.getB();
        final var norm = Math.sqrt(a * a + b * b);
        if (norm == 0.0) {
            throw new CoincidentLinesException();
        }
        return new double[]{a / norm, b / norm, line.getC() / norm};
    }

    /**
     * Estimates the rotation angle from the average of doubled angle differences between output and input
     * normals, which is invariant to the unknown sign of each line.
     * The returned angle is defined modulo π (the π ambiguity must be resolved by the caller).
     *
     * @param inputParams  normalized input line parameters (a, b, c), as returned by
     *                     {@link #normalizedParameters(Line2D)}.
     * @param outputParams normalized output line parameters (a, b, c), as returned by
     *                     {@link #normalizedParameters(Line2D)}.
     * @return rotation angle in radians, in range (-π/2, π/2].
     */
    static double averageRotationAngle(final double[][] inputParams, final double[][] outputParams) {
        var sumSin = 0.0;
        var sumCos = 0.0;
        for (var i = 0; i < inputParams.length; i++) {
            final var in = inputParams[i];
            final var out = outputParams[i];
            final var delta = Math.atan2(out[1], out[0]) - Math.atan2(in[1], in[0]);
            sumSin += Math.sin(2.0 * delta);
            sumCos += Math.cos(2.0 * delta);
        }
        return 0.5 * Math.atan2(sumSin, sumCos);
    }
}
