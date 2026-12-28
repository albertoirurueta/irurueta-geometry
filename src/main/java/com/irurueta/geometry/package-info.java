/*
 * Copyright (C) 2012 Alberto Irurueta Carro (alberto@irurueta.com)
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
 * This package contains classes to work with basic geometric entities such as
 * 2D or 3D points, lines, planes, 2D or 3D triangles or polygons, circles,
 * spheres, rotations, transformations etc.
 * <p>
 * It also contains triangulators of point sets and polygons (including Delaunay triangulations of 2D and 3D point
 * sets, used to build Voronoi diagrams) and the exceptions raised when they cannot be computed.
 * </p>
 * <p>
 * Finally, it contains axis-aligned boxes (hyper-rectangles) of any number of dimensions and k-D trees of points
 * of any number of dimensions, used for point location and nearest point searches.
 * </p>
 * <p>
 * Distances between uncertain 3D points, and lengths of paths through them, can be computed together with their
 * variance using {@link com.irurueta.geometry.DistanceUncertainty3D}.
 * </p>
 * <p>
 * Entities that can be deep copied implement the {@link com.irurueta.geometry.Copyable} interface.
 * </p>
 */
package com.irurueta.geometry;
