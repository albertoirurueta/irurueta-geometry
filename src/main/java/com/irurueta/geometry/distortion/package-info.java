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

/**
 * This package contains lens distortion models that can be applied to 2D points.
 * <p>
 * Unless a class states otherwise, points are expressed in normalised image coordinates, that is, coordinates
 * obtained after removing the effect of the intrinsic parameters of a camera (principal point, focal lengths and
 * skew), so that the optical axis crosses the origin and the focal length is one.
 * {@link com.irurueta.geometry.distortion.RadialDistortion} is the exception: it also accepts a distortion center
 * and intrinsic parameters, and with its default values (focal lengths equal to one, no skew and a center at the
 * origin) it works in normalised coordinates too.
 * <p>
 * Every model extends {@link com.irurueta.geometry.distortion.Distortion}, exposes its coefficients as an array
 * through {@link com.irurueta.geometry.distortion.Distortion#getParameters()} and
 * {@link com.irurueta.geometry.distortion.Distortion#setParameters(double[])}, and is identified by a
 * {@link com.irurueta.geometry.distortion.DistortionKind}, which documents the order of its parameters.
 * The following models are implemented:
 * <ul>
 *     <li>{@link com.irurueta.geometry.distortion.RadialDistortion}: Brown's radial distortion with any number
 *     of coefficients.</li>
 *     <li>{@link com.irurueta.geometry.distortion.BrownConradyDistortion}: radial and tangential distortion
 *     (OpenCV, COLMAP).</li>
 *     <li>{@link com.irurueta.geometry.distortion.RationalDistortion}: rational radial and tangential
 *     distortion (OpenCV, COLMAP).</li>
 *     <li>{@link com.irurueta.geometry.distortion.KannalaBrandtDistortion}: fisheye distortion.</li>
 *     <li>{@link com.irurueta.geometry.distortion.FieldOfViewDistortion}: field of view distortion.</li>
 *     <li>{@link com.irurueta.geometry.distortion.ThinPrismFisheyeDistortion}: fisheye distortion with thin
 *     prism terms.</li>
 *     <li>{@link com.irurueta.geometry.distortion.DivisionDistortion}: division model.</li>
 * </ul>
 * Other classes of this package are:
 * <ul>
 *     <li>{@link com.irurueta.geometry.distortion.NormalizedDistortion}: base class of the models that work in
 *     normalised coordinates.</li>
 *     <li>{@link com.irurueta.geometry.distortion.InverseDistortion}: swaps the distorting and un-distorting
 *     directions of any model, for tools such as VisualSfM NVM.</li>
 *     <li>{@link com.irurueta.geometry.distortion.DistortedPinholeCamera}: a pinhole camera followed by a
 *     distortion, working in pixels.</li>
 * </ul>
 * Estimators of these models are in the {@code com.irurueta.geometry.distortion.estimators} package.
 * <p>
 * See the documentation pages
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/lens-distortion.html">Lens Distortion</a> and
 * <a href="https://albertoirurueta.github.io/irurueta-geometry/irurueta-geometry/latest/distorted-pinhole-camera.html">Camera with lens distortion: DistortedPinholeCamera</a>.
 */
package com.irurueta.geometry.distortion;
