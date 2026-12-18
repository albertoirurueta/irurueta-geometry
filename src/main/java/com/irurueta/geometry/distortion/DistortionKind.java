/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.geometry.distortion;

/**
 * Kind of distortion.
 * Each kind documents the number and order of the parameters returned by
 * {@link Distortion#getParameters()} and accepted by {@link Distortion#setParameters(double[])}.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/lens-distortion.html">Lens Distortion</a>.
 */
public enum DistortionKind {
    /**
     * Brown radial distortion. Parameters: any number of radial coefficients {@code k1, k2, ...}.
     */
    BROWN_RADIAL_DISTORTION(DistortionKind.VARIABLE_NUM_PARAMETERS),

    /**
     * Brown-Conrady distortion. Parameters: {@code k1, k2, p1, p2, k3}.
     */
    BROWN_CONRADY_DISTORTION(5),

    /**
     * Rational distortion. Parameters: {@code k1, k2, p1, p2, k3, k4, k5, k6}.
     */
    RATIONAL_DISTORTION(8),

    /**
     * Kannala-Brandt fisheye distortion. Parameters: {@code k1, k2, k3, k4}.
     */
    KANNALA_BRANDT_DISTORTION(4),

    /**
     * Field of view distortion. Parameters: {@code omega}.
     */
    FIELD_OF_VIEW_DISTORTION(1),

    /**
     * Thin prism fisheye distortion. Parameters: {@code k1, k2, p1, p2, k3, k4, sx1, sy1}.
     */
    THIN_PRISM_FISHEYE_DISTORTION(8),

    /**
     * Division distortion. Parameters: {@code lambda}.
     */
    DIVISION_DISTORTION(1);

    /**
     * Value returned by {@link #getNumParameters()} when the number of parameters is not fixed.
     */
    public static final int VARIABLE_NUM_PARAMETERS = -1;

    /**
     * Number of parameters of this kind of distortion, or {@link #VARIABLE_NUM_PARAMETERS}.
     */
    private final int numParameters;

    /**
     * Constructor.
     *
     * @param numParameters number of parameters or {@link #VARIABLE_NUM_PARAMETERS} if it is not fixed.
     */
    DistortionKind(final int numParameters) {
        this.numParameters = numParameters;
    }

    /**
     * Gets the number of parameters of this kind of distortion.
     *
     * @return number of parameters, or {@link #VARIABLE_NUM_PARAMETERS} if any number is allowed.
     */
    public int getNumParameters() {
        return numParameters;
    }
}
