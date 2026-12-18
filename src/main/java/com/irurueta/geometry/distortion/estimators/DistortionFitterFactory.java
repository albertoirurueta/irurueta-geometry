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
 * Creates the fitter that corresponds to a kind of distortion.
 * <p>
 * See the documentation page
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distortion-estimators.html">Distortion estimators: overview</a>.
 */
final class DistortionFitterFactory {

    /**
     * Message of the exception thrown for unsupported kinds.
     */
    static final String UNSUPPORTED_KIND_MESSAGE = "kind must not be null nor BROWN_RADIAL_DISTORTION. "
            + "Use RadialDistortionEstimator for radial distortion";

    /**
     * Constructor. Not instantiable.
     */
    private DistortionFitterFactory() {
    }

    /**
     * Creates a new fitter.
     *
     * @param kind kind of distortion.
     * @return a new fitter.
     * @throws IllegalArgumentException if kind is null or {@link DistortionKind#BROWN_RADIAL_DISTORTION}.
     */
    static DistortionFitter create(final DistortionKind kind) {
        if (kind == null) {
            throw new IllegalArgumentException(UNSUPPORTED_KIND_MESSAGE);
        }
        return switch (kind) {
            case BROWN_CONRADY_DISTORTION -> new BrownConradyDistortionFitter();
            case RATIONAL_DISTORTION -> new RationalDistortionFitter();
            case KANNALA_BRANDT_DISTORTION -> new KannalaBrandtDistortionFitter();
            case FIELD_OF_VIEW_DISTORTION -> new FieldOfViewDistortionFitter();
            case THIN_PRISM_FISHEYE_DISTORTION -> new ThinPrismFisheyeDistortionFitter();
            case DIVISION_DISTORTION -> new DivisionDistortionFitter();
            case BROWN_RADIAL_DISTORTION -> throw new IllegalArgumentException(UNSUPPORTED_KIND_MESSAGE);
        };
    }
}
