/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;

class EllipsoidTest {

    private static final double ABSOLUTE_ERROR = 1e-6;
    private static final double MIN_RANDOM_VALUE = -100.0;
    private static final double MAX_RANDOM_VALUE = 100.0;

    private static final double MIN_RANDOM_DEGREES = -180.0;
    private static final double MAX_RANDOM_DEGREES = 180.0;

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() {
        // test empty constructor.
        var ellipsoid = new Ellipsoid();

        // check center is at origin and axes are unitary
        assertTrue(ellipsoid.getCenter().equals(new InhomogeneousPoint3D(0.0, 0.0, 0.0), ABSOLUTE_ERROR));
        assertArrayEquals(new double[]{1.0, 1.0, 1.0}, ellipsoid.getSemiAxesLengths(), ABSOLUTE_ERROR);
        assertEquals(ellipsoid.getRotation(), Rotation3D.create());

        // test constructor with center, axes and rotation
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        randomizer.fill(semiAxesLengths, MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE);
        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var rotation = new Quaternion(roll, pitch, yaw);
        ellipsoid = new Ellipsoid(center, semiAxesLengths, rotation);

        // check correctness
        assertEquals(center, ellipsoid.getCenter());
        assertArrayEquals(semiAxesLengths, ellipsoid.getSemiAxesLengths(), 0.0);
        assertEquals(rotation, ellipsoid.getRotation());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new Ellipsoid(center, new double[1], rotation));
    }

    @Test
    void setCenter_whenValid_getCenterReturnsSameValue() {
        final var ellipsoid = new Ellipsoid();

        // check default value
        assertTrue(ellipsoid.getCenter().equals(new InhomogeneousPoint3D(0.0, 0.0, 0.0), ABSOLUTE_ERROR));

        // set new value
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(randomizer.nextDouble(
                MIN_RANDOM_VALUE, MAX_RANDOM_VALUE), randomizer.nextDouble(
                MIN_RANDOM_VALUE, MAX_RANDOM_VALUE), randomizer.nextDouble(
                MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        ellipsoid.setCenter(center);

        // check correctness
        assertEquals(center, ellipsoid.getCenter());
    }

    @Test
    void setSemiAxesLengths_whenValid_getSemiAxesLengthsReturnsSameValue() {
        final var ellipsoid = new Ellipsoid();

        // check default value
        assertArrayEquals(new double[]{1.0, 1.0, 1.0}, ellipsoid.getSemiAxesLengths(), ABSOLUTE_ERROR);

        // set new value
        final var axes = new double[Ellipsoid.DIMENSIONS];
        ellipsoid.setSemiAxesLengths(axes);

        // check correctness
        assertSame(axes, ellipsoid.getSemiAxesLengths());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> ellipsoid.setSemiAxesLengths(new double[1]));
    }

    @Test
    void setRotation_whenValid_getRotationReturnsSameValue() {
        final var ellipsoid = new Ellipsoid();

        // check default value
        assertEquals(ellipsoid.getRotation(), Rotation3D.create());

        // set new value
        final var randomizer = new UniformRandomizer();
        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var rotation = new Quaternion(roll, pitch, yaw);
        ellipsoid.setRotation(rotation);

        // check correctness
        assertEquals(rotation, ellipsoid.getRotation());
    }

    @Test
    void setCenterAxesAndRotation_whenValid_gettersReturnSameValues() {
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        randomizer.fill(semiAxesLengths, MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE);
        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var rotation = new Quaternion(roll, pitch, yaw);
        final var ellipsoid = new Ellipsoid();
        ellipsoid.setCenterAxesAndRotation(center, semiAxesLengths, rotation);

        // check correctness
        assertEquals(center, ellipsoid.getCenter());
        assertArrayEquals(semiAxesLengths, ellipsoid.getSemiAxesLengths(), 0.0);
        assertEquals(rotation, ellipsoid.getRotation());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> ellipsoid.setCenterAxesAndRotation(center, new double[1], rotation));
    }

    @Test
    void getVolume_whenValid_returnsExpectedVolume() {
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        randomizer.fill(semiAxesLengths, MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE);
        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var rotation = new Quaternion(roll, pitch, yaw);
        final var ellipsoid = new Ellipsoid(center, semiAxesLengths, rotation);

        // check correctness
        final var a = semiAxesLengths[0];
        final var b = semiAxesLengths[1];
        final var c = semiAxesLengths[2];

        assertEquals(ellipsoid.getVolume(), 4.0 / 3.0 * Math.PI * a * b * c, ABSOLUTE_ERROR);

        // test from circle
        final var radius = randomizer.nextDouble(MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE);
        final var sphere = new Sphere(center, radius);
        ellipsoid.setFromSphere(sphere);

        assertEquals(sphere.getVolume(), ellipsoid.getVolume(), ABSOLUTE_ERROR);
    }

    @Test
    void getSurface_whenValid_returnsExpectedSurface() {
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        randomizer.fill(semiAxesLengths, MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE);
        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var rotation = new Quaternion(roll, pitch, yaw);
        final var ellipsoid = new Ellipsoid(center, semiAxesLengths, rotation);

        // check correctness
        final var a = semiAxesLengths[0];
        final var b = semiAxesLengths[1];
        final var c = semiAxesLengths[2];

        final var p = 1.6075;
        assertEquals(4.0 * Math.PI * Math.pow(
                (Math.pow(a * b, p) + Math.pow(a * c, p) + Math.pow(b * c, p)) / 3.0, 1.0 / p), ellipsoid.getSurface(),
                ABSOLUTE_ERROR);

        // test from circle
        final var radius = randomizer.nextDouble(MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE);
        final var sphere = new Sphere(center, radius);
        ellipsoid.setFromSphere(sphere);

        assertEquals(sphere.getSurface(), ellipsoid.getSurface(), ABSOLUTE_ERROR);
    }

    @Test
    void toQuadric_whenValid_returnsEquivalentQuadric() throws GeometryException {
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var radius = randomizer.nextDouble(MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE);
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        Arrays.fill(semiAxesLengths, radius);
        final var rotation = Rotation3D.create();
        final var ellipsoid = new Ellipsoid(center, semiAxesLengths, rotation);
        final var quadric1 = ellipsoid.toQuadric();

        final var sphere = new Sphere(center, radius);
        final var quadric2 = sphere.toQuadric();

        quadric1.normalize();
        quadric2.normalize();

        assertEquals(Math.abs(quadric1.getA()), Math.abs(quadric2.getA()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getB()), Math.abs(quadric2.getB()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getC()), Math.abs(quadric2.getC()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getD()), Math.abs(quadric2.getD()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getE()), Math.abs(quadric2.getE()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getF()), Math.abs(quadric2.getF()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getG()), Math.abs(quadric2.getG()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getH()), Math.abs(quadric2.getH()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getI()), Math.abs(quadric2.getI()), ABSOLUTE_ERROR);
        assertEquals(Math.abs(quadric1.getJ()), Math.abs(quadric2.getJ()), ABSOLUTE_ERROR);
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var center = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var semiAxesLengths = new double[Ellipsoid.DIMENSIONS];
        randomizer.fill(semiAxesLengths, MAX_RANDOM_VALUE / 2.0, MAX_RANDOM_VALUE);
        final var roll = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var pitch = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var yaw = Utils.convertToRadians(randomizer.nextDouble(MIN_RANDOM_DEGREES, MAX_RANDOM_DEGREES));
        final var rotation = new Quaternion(roll, pitch, yaw);

        final var ellipsoid1 = new Ellipsoid(center, semiAxesLengths, rotation);

        // check
        assertSame(center, ellipsoid1.getCenter());
        assertSame(semiAxesLengths, ellipsoid1.getSemiAxesLengths());
        assertSame(rotation, ellipsoid1.getRotation());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(ellipsoid1);
        final var ellipsoid2 = SerializationHelper.<Ellipsoid>deserialize(bytes);

        // check
        assertEquals(ellipsoid1.getCenter(), ellipsoid2.getCenter());
        assertArrayEquals(ellipsoid1.getSemiAxesLengths(), ellipsoid2.getSemiAxesLengths(), 0.0);
        assertEquals(ellipsoid1.getRotation(), ellipsoid2.getRotation());
    }

    @Test
    void constructor_whenCopyingInstance_copiesState() {
        for (final var center : new Point3D[]{new HomogeneousPoint3D(1.0, 2.0, 3.0, 0.5), new InhomogeneousPoint3D(1.0, 2.0, 3.0)}) {
            final var source = new Ellipsoid(center, new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));

            final var copy = new Ellipsoid(source);

            assertNotSame(source, copy);
            assertSameState(source, copy);
        }
    }

    @Test
    void constructor_whenCopyingNullInstance_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new Ellipsoid((Ellipsoid) null));
    }

    @Test
    void copy_whenCalled_returnsEqualIndependentInstance() {
        for (final var center : new Point3D[]{new HomogeneousPoint3D(1.0, 2.0, 3.0, 0.5), new InhomogeneousPoint3D(1.0, 2.0, 3.0)}) {
            final var source = new Ellipsoid(center, new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));

            final var copy = source.copy();

            assertSame(Ellipsoid.class, copy.getClass());
            assertNotSame(source, copy);
            assertSameState(source, copy);
        }
    }

    @Test
    void copyFrom_whenValidInstance_copiesState() {
        for (final var center : new Point3D[]{new HomogeneousPoint3D(1.0, 2.0, 3.0, 0.5), new InhomogeneousPoint3D(1.0, 2.0, 3.0)}) {
            final var source = new Ellipsoid(center, new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));
            final var destination = new Ellipsoid(new InhomogeneousPoint3D(8.0, 9.0, 10.0), new double[]{4.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));

            destination.copyFrom(source);

            assertSameState(source, destination);
        }
    }

    @Test
    void copyFrom_whenCopied_isIndependentInBothDirections() {
        final var source = new Ellipsoid(new HomogeneousPoint3D(1.0, 2.0, 3.0, 0.5), new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));
        final var copy = source.copy();
        final var original = source.copy();

        mutate(copy);
        assertSameState(original, source);
        assertNotEquals(source.getSemiAxesLengths()[0], copy.getSemiAxesLengths()[0], 0.0);

        final var copy2 = source.copy();
        mutate(source);
        assertSameState(original, copy2);
        assertNotEquals(source.getSemiAxesLengths()[0], copy2.getSemiAxesLengths()[0], 0.0);
    }

    @Test
    void copyFrom_whenDestinationHasNestedObjects_doesNotModifyPreviousNestedObjects() {
        final var source = new Ellipsoid(new HomogeneousPoint3D(1.0, 2.0, 3.0, 0.5), new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));
        final var destination = new Ellipsoid(new InhomogeneousPoint3D(8.0, 9.0, 10.0), new double[]{4.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));
        final var previous = nested(destination);
        final var snapshots = new Point3D[previous.length];
        for (var i = 0; i < previous.length; i++) {
            snapshots[i] = previous[i].copy();
        }

        destination.copyFrom(source);

        final var current = nested(destination);
        for (var i = 0; i < previous.length; i++) {
            assertEquals(snapshots[i], previous[i]);
            assertNotSame(previous[i], current[i]);
            assertNotSame(nested(source)[i], current[i]);
        }
    }

    @Test
    void copyFrom_whenDifferentConcreteClass_throwsIllegalArgumentExceptionAndLeavesDestinationUnmodified() {
        final var source = new Ellipsoid() {
        };
        final var destination = new Ellipsoid(new InhomogeneousPoint3D(1.0, 2.0, 3.0), new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));
        final var expected = destination.copy();

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(source));

        assertSameState(expected, destination);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new Ellipsoid(new InhomogeneousPoint3D(1.0, 2.0, 3.0), new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() {
        final var instance = new Ellipsoid(new HomogeneousPoint3D(1.0, 2.0, 3.0, 0.5), new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));
        final var expected = instance.copy();

        instance.copyFrom(instance);

        assertSameState(expected, instance);
    }

    @Test
    void copyTo_whenValidInstance_copiesState() {
        final var source = new Ellipsoid(new HomogeneousPoint3D(1.0, 2.0, 3.0, 0.5), new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));
        final var result = new Ellipsoid(new InhomogeneousPoint3D(8.0, 9.0, 10.0), new double[]{4.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));

        source.copyTo(result);

        assertSameState(source, result);
        assertNotSame(source, result);
    }

    @Test
    void copyTo_whenDifferentConcreteClass_throwsIllegalArgumentExceptionAndLeavesResultUnmodified() {
        final var source = new Ellipsoid(new InhomogeneousPoint3D(1.0, 2.0, 3.0), new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));
        final var result = new Ellipsoid() {
        };
        final var expected = new Ellipsoid();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertSameState(expected, result);
    }

    @Test
    void copyFrom_whenRotationCopyFails_leavesDestinationUnmodified() {
        final var failing = new Quaternion() {
            @Override
            public Quaternion copy() {
                throw new IllegalStateException();
            }
        };
        final var source = new Ellipsoid(new InhomogeneousPoint3D(1.0, 2.0, 3.0), new double[]{3.0, 2.0, 1.0}, failing);
        final var center = new InhomogeneousPoint3D(4.0, 5.0, 6.0);
        final var rotation = new Quaternion();
        final var destination = new Ellipsoid(center, new double[]{6.0, 5.0, 4.0}, rotation);

        assertThrows(IllegalStateException.class, () -> destination.copyFrom(source));

        assertSame(center, destination.getCenter());
        assertArrayEquals(new double[]{6.0, 5.0, 4.0}, destination.getSemiAxesLengths(), 0.0);
        assertSame(rotation, destination.getRotation());
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new Ellipsoid(new InhomogeneousPoint3D(1.0, 2.0, 3.0), new double[]{3.0, 2.0, 1.0}, new Quaternion(0.1, 0.2, 0.3));

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }

    @Test
    void copy_whenAnyRotationType_keepsConcreteRotationType() {
        final var rotations = new Rotation3D[]{new Quaternion(0.1, 0.2, 0.3), new AxisRotation3D(0.0, 0.0, 1.0, 0.5),
                new MatrixRotation3D(0.1, 0.2, 0.3)};
        for (final var rotation : rotations) {
            final var source = new Ellipsoid(new InhomogeneousPoint3D(1.0, 2.0, 3.0), new double[]{3.0, 2.0, 1.0},
                    rotation);

            final var copy = source.copy();

            assertSame(rotation.getClass(), copy.getRotation().getClass());
            assertNotSame(rotation, copy.getRotation());
            assertEquals(rotation, copy.getRotation());
        }
    }

    private static Point3D[] nested(final Ellipsoid x) {
        return new Point3D[]{x.getCenter()};
    }

    private static void mutate(final Ellipsoid x) {
        x.getSemiAxesLengths()[0] += 1.0;
        for (final var p : nested(x)) {
            p.setInhomogeneousCoordinates(p.getInhomX() + 10.0, p.getInhomY() + 10.0, p.getInhomZ() + 10.0);
        }
    }

    private static void assertSameState(final Ellipsoid a, final Ellipsoid b) {
        final var pa = nested(a);
        final var pb = nested(b);
        assertEquals(pa.length, pb.length);
        for (var i = 0; i < pa.length; i++) {
            assertEquals(pa[i], pb[i]);
            assertSame(pa[i].getClass(), pb[i].getClass());
        }
        assertArrayEquals(a.getSemiAxesLengths(), b.getSemiAxesLengths(), 0.0);
        assertEquals(a.getRotation(), b.getRotation());
        assertEquals(a.getRotation().getClass(), b.getRotation().getClass());
    }
}
