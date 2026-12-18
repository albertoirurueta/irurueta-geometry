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

class ThinPrismFisheyeDistortionFitterTest extends AbstractDistortionFitterTest {

    @Override
    protected DistortionFitter createFitter() {
        return new ThinPrismFisheyeDistortionFitter();
    }

    @Override
    protected DistortionKind expectedKind() {
        return DistortionKind.THIN_PRISM_FISHEYE_DISTORTION;
    }

    @Override
    protected int expectedMinNumberOfPoints() {
        return 6;
    }

    @Override
    protected double[] parameters() {
        return new double[]{0.05, -0.01, 0.001, -0.002, 0.003, -0.001, 0.002, -0.003};
    }
}
