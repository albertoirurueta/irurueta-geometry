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
package com.irurueta.geometry;

import com.irurueta.geometry.distortion.BrownConradyDistortion;
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.DivisionDistortion;
import com.irurueta.geometry.distortion.FieldOfViewDistortion;
import com.irurueta.geometry.distortion.InverseDistortion;
import com.irurueta.geometry.distortion.KannalaBrandtDistortion;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RationalDistortion;
import com.irurueta.geometry.distortion.ThinPrismFisheyeDistortion;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

import java.lang.reflect.Modifier;
import java.util.List;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Checks by reflection that every concrete entity of the library implements {@link Copyable}, overrides
 * {@code copy()} with its own class as return type and has a public copy constructor.
 */
class CopyableEntitiesTest {

    /**
     * Concrete classes that must have a copy constructor. {@link InverseDistortion} is not listed because
     * {@code new InverseDistortion(inverseDistortion)} already wraps the argument.
     */
    private static final List<Class<?>> WITH_COPY_CONSTRUCTOR = List.of(
            // points
            HomogeneousPoint2D.class, InhomogeneousPoint2D.class, HomogeneousPoint3D.class,
            InhomogeneousPoint3D.class, InhomogeneousPointND.class,
            // lines, planes, conics and quadrics
            Line2D.class, Line3D.class, Plane.class, Conic.class, DualConic.class, Quadric.class,
            DualQuadric.class,
            // figures
            Circle.class, Ellipse.class, Sphere.class, Ellipsoid.class, Rectangle.class, Triangle2D.class,
            Triangle3D.class, Polygon2D.class, Polygon3D.class,
            // boxes
            Box2D.class, Box3D.class, BoxND.class, KDTree.BoxNode.class,
            // rotations
            Rotation2D.class, AxisRotation3D.class, MatrixRotation3D.class, Quaternion.class,
            // affine parameters
            AffineParameters2D.class, AffineParameters3D.class,
            // transformations
            EuclideanTransformation2D.class, MetricTransformation2D.class, AffineTransformation2D.class,
            ProjectiveTransformation2D.class, EuclideanTransformation3D.class, MetricTransformation3D.class,
            AffineTransformation3D.class, ProjectiveTransformation3D.class,
            // cameras
            PinholeCamera.class, PinholeCameraIntrinsicParameters.class,
            // accuracies
            Accuracy2D.class, Accuracy3D.class,
            // distortions
            RadialDistortion.class, BrownConradyDistortion.class, RationalDistortion.class,
            KannalaBrandtDistortion.class, FieldOfViewDistortion.class, ThinPrismFisheyeDistortion.class,
            DivisionDistortion.class, DistortedPinholeCamera.class);

    @ParameterizedTest
    @MethodSource("copyableClasses")
    void copyableClass_whenConcreteEntity_implementsCopyable(final Class<?> type) {
        assertFalse(Modifier.isAbstract(type.getModifiers()));
        assertTrue(Copyable.class.isAssignableFrom(type), type + " must implement Copyable");
    }

    @ParameterizedTest
    @MethodSource("copyableClasses")
    void copyableClass_whenConcreteEntity_declaresCopyWithOwnReturnType(final Class<?> type)
            throws NoSuchMethodException {
        final var method = type.getDeclaredMethod("copy");

        assertEquals(type, method.getReturnType());
        assertTrue(Modifier.isPublic(method.getModifiers()));
    }

    @ParameterizedTest
    @MethodSource("copyableClasses")
    void copyableClass_whenConcreteEntity_allowsSubclassesToOverrideCopyMethods(final Class<?> type) {
        for (final var method : type.getMethods()) {
            if (method.getName().startsWith("copy") && method.getDeclaringClass() != Object.class) {
                assertFalse(Modifier.isFinal(method.getModifiers()), method + " must not be final");
            }
        }
    }

    @ParameterizedTest
    @MethodSource("classesWithCopyConstructor")
    void copyableClass_whenConcreteEntity_hasPublicCopyConstructor(final Class<?> type)
            throws NoSuchMethodException {
        final var constructor = type.getConstructor(type);

        assertNotNull(constructor);
        assertTrue(Modifier.isPublic(constructor.getModifiers()));
    }

    @Test
    void inverseDistortion_whenCopyConstructorLookedUp_doesNotHaveIt() {
        assertThrows(NoSuchMethodException.class, () -> InverseDistortion.class.getConstructor(
                InverseDistortion.class));
    }

    private static Stream<Class<?>> classesWithCopyConstructor() {
        return WITH_COPY_CONSTRUCTOR.stream();
    }

    private static Stream<Class<?>> copyableClasses() {
        return Stream.concat(WITH_COPY_CONSTRUCTOR.stream(), Stream.of(InverseDistortion.class));
    }
}
