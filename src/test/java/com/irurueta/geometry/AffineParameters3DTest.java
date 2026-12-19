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
package com.irurueta.geometry;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;

class AffineParameters3DTest {

    private static final double MIN_RANDOM_VALUE = -100.0;
    private static final double MAX_RANDOM_VALUE = 100.0;

    private static final int INHOM_COORDS = 3;

    private static final double ABSOLUTE_ERROR = 1e-8;

    @Test
    void constructor_whenAllOverloads_setsExpectedValues() throws WrongSizeException {
        // Test empty constructor
        var params = new AffineParameters3D();

        // check correctness
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleX(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleY(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleZ(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessXY(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessXZ(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessYZ(), 0.0);

        // Test constructor with scale
        final var randomizer = new UniformRandomizer();
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        params = new AffineParameters3D(scale);

        // check correctness
        assertEquals(scale, params.getScaleX(), 0.0);
        assertEquals(scale, params.getScaleY(), 0.0);
        assertEquals(scale, params.getScaleZ(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessXY(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessXZ(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessYZ(), 0.0);

        // Test constructor with scale and skewness
        final var skewness = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        params = new AffineParameters3D(scale, skewness);

        // check correctness
        assertEquals(scale, params.getScaleX(), 0.0);
        assertEquals(scale, params.getScaleY(), 0.0);
        assertEquals(scale, params.getScaleZ(), 0.0);
        assertEquals(skewness, params.getSkewnessXY(), 0.0);
        assertEquals(skewness, params.getSkewnessXZ(), 0.0);
        assertEquals(skewness, params.getSkewnessYZ(), 0.0);

        // Test constructor with scaleX, scaleY, scaleZ, skewnessXY, skewnessXZ
        // and skewnessYZ
        final var scaleX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scaleY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scaleZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessXY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessXZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessYZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        params = new AffineParameters3D(scaleX, scaleY, scaleZ, skewnessXY, skewnessXZ, skewnessYZ);

        // check correctness
        assertEquals(scaleX, params.getScaleX(), 0.0);
        assertEquals(scaleY, params.getScaleY(), 0.0);
        assertEquals(scaleZ, params.getScaleZ(), 0.0);
        assertEquals(skewnessXY, params.getSkewnessXY(), 0.0);
        assertEquals(skewnessXZ, params.getSkewnessXZ(), 0.0);
        assertEquals(skewnessYZ, params.getSkewnessYZ(), 0.0);

        // test constructor with matrix
        final var m = new Matrix(INHOM_COORDS, INHOM_COORDS);
        m.setElementAt(0, 0, scaleX);
        m.setElementAt(1, 1, scaleY);
        m.setElementAt(2, 2, scaleZ);
        m.setElementAt(0, 1, skewnessXY);
        m.setElementAt(0, 2, skewnessXZ);
        m.setElementAt(1, 2, skewnessYZ);

        params = new AffineParameters3D(m);

        // check correctness
        assertEquals(scaleX, params.getScaleX(), 0.0);
        assertEquals(scaleY, params.getScaleY(), 0.0);
        assertEquals(scaleZ, params.getScaleZ(),  0.0);
        assertEquals(skewnessXY, params.getSkewnessXY(), 0.0);
        assertEquals(skewnessXZ, params.getSkewnessXZ(), 0.0);
        assertEquals(skewnessYZ, params.getSkewnessYZ(), 0.0);

        // Force IllegalArgumentException (invalid size)
        final var badM1 = new Matrix(INHOM_COORDS + 1, INHOM_COORDS + 1);
        assertThrows(IllegalArgumentException.class, () -> new AffineParameters3D(badM1));

        // Force IllegalArgumentException (non upper triangular matrix
        final var badM2 = new Matrix(INHOM_COORDS, INHOM_COORDS);
        badM2.setElementAt(1, 0, 1.0);
        assertThrows(IllegalArgumentException.class, () -> new AffineParameters3D(badM2));

        // Test constructor with matrix and threshold
        final var threshold = randomizer.nextDouble();
        params = new AffineParameters3D(m, threshold);

        // check correctness
        assertEquals(scaleX, params.getScaleX(), 0.0);
        assertEquals(scaleY, params.getScaleY(), 0.0);
        assertEquals(scaleZ, params.getScaleZ(), 0.0);
        assertEquals(skewnessXY, params.getSkewnessXY(), 0.0);
        assertEquals(skewnessXZ, params.getSkewnessXZ(), 0.0);
        assertEquals(skewnessYZ, params.getSkewnessYZ(), 0.0);

        // Force IllegalArgumentException (invalid size)
        assertThrows(IllegalArgumentException.class, () -> new AffineParameters3D(badM1, threshold));

        // Force IllegalArgumentException (non upper triangular matrix)
        badM2.setElementAt(1, 0, threshold + 1.0);
        assertThrows(IllegalArgumentException.class, () -> new AffineParameters3D(badM2));

        // Force IllegalArgumentException (with negative threshold)
        assertThrows(IllegalArgumentException.class, () -> new AffineParameters3D(m, -threshold));
    }

    @Test
    void setScaleX_whenValid_getScaleXReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var scaleX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params = new AffineParameters3D();

        // check default values
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleX(), 0.0);

        // set new value
        params.setScaleX(scaleX);

        // check correctness
        assertEquals(scaleX, params.getScaleX(), 0.0);
    }

    @Test
    void setScaleY_whenValid_getScaleYReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var scaleY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params = new AffineParameters3D();

        // check default values
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleY(), 0.0);

        // set new value
        params.setScaleY(scaleY);

        // check correctness
        assertEquals(scaleY, params.getScaleY(), 0.0);
    }

    @Test
    void setScaleZ_whenValid_getScaleZReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var scaleZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params = new AffineParameters3D();

        // check default values
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleZ(), 0.0);

        // set new value
        params.setScaleZ(scaleZ);

        // check correctness
        assertEquals(scaleZ, params.getScaleZ(), 0.0);
    }

    @Test
    void setScale_whenValid_setsBothScales() {
        final var randomizer = new UniformRandomizer();
        final var scale = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params = new AffineParameters3D();

        // check default values
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleX(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleY(), 0.0);
        assertEquals(AffineParameters3D.DEFAULT_SCALE, params.getScaleZ(), 0.0);

        // set new value
        params.setScale(scale);

        // check correctness
        assertEquals(scale, params.getScaleX(), 0.0);
        assertEquals(scale, params.getScaleY(), 0.0);
        assertEquals(scale, params.getScaleZ(), 0.0);
    }

    @Test
    void setSkewnessXY_whenValid_getSkewnessXYReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var skewnessXY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params = new AffineParameters3D();

        // check default values
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessXY(), 0.0);

        // set new value
        params.setSkewnessXY(skewnessXY);

        // check correctness
        assertEquals(skewnessXY, params.getSkewnessXY(), 0.0);
    }

    @Test
    void setSkewnessXZ_whenValid_getSkewnessXZReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var skewnessXZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params = new AffineParameters3D();

        // check default values
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessXZ(), 0.0);

        // set new value
        params.setSkewnessXZ(skewnessXZ);

        // check correctness
        assertEquals(skewnessXZ, params.getSkewnessXZ(), 0.0);
    }

    @Test
    void setSkewnessYZ_whenValid_getSkewnessYZReturnsSameValue() {
        final var randomizer = new UniformRandomizer();
        final var skewnessYZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params = new AffineParameters3D();

        // check default values
        assertEquals(AffineParameters3D.DEFAULT_SKEWNESS, params.getSkewnessYZ(), 0.0);

        // set new value
        params.setSkewnessYZ(skewnessYZ);

        // check correctness
        assertEquals(skewnessYZ, params.getSkewnessYZ(), 0.0);
    }

    @Test
    void asMatrix_whenValid_returnsExpectedMatrix() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        final double scaleX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scaleY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scaleZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessXY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessXZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessYZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params = new AffineParameters3D(scaleX, scaleY, scaleZ, skewnessXY, skewnessXZ, skewnessYZ);

        final var expectedMatrix = new Matrix(INHOM_COORDS, INHOM_COORDS);
        expectedMatrix.initialize(0.0);
        expectedMatrix.setElementAt(0, 0, scaleX);
        expectedMatrix.setElementAt(1, 1, scaleY);
        expectedMatrix.setElementAt(2, 2, scaleZ);
        expectedMatrix.setElementAt(0, 1, skewnessXY);
        expectedMatrix.setElementAt(0, 2, skewnessXZ);
        expectedMatrix.setElementAt(1, 2, skewnessYZ);

        final var m1 = params.asMatrix();
        final var m2 = new Matrix(INHOM_COORDS, INHOM_COORDS);
        params.asMatrix(m2);

        assertTrue(expectedMatrix.equals(m1, ABSOLUTE_ERROR));
        assertTrue(expectedMatrix.equals(m2, ABSOLUTE_ERROR));
    }

    @Test
    void fromMatrix_whenValidOrInvalidMatrix_validatesAndSetsParameters() throws WrongSizeException {
        final var randomizer = new UniformRandomizer();
        final var scaleX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scaleY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scaleZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessXY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessXZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessYZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var threshold = randomizer.nextDouble();

        // build valid matrix
        final var m = new Matrix(INHOM_COORDS, INHOM_COORDS);
        m.setElementAt(0, 0, scaleX);
        m.setElementAt(1, 1, scaleY);
        m.setElementAt(2, 2, scaleZ);
        m.setElementAt(0, 1, skewnessXY);
        m.setElementAt(0, 2, skewnessXZ);
        m.setElementAt(1, 2, skewnessYZ);

        // check matrix is valid
        assertTrue(AffineParameters3D.isValidMatrix(m));
        assertTrue(AffineParameters3D.isValidMatrix(m, threshold));

        // Force IllegalArgumentException when checking validity (negative
        // threshold)
        assertThrows(IllegalArgumentException.class, () -> AffineParameters3D.isValidMatrix(m, -threshold));

        final var params = new AffineParameters3D();

        // set parameters from matrix
        params.fromMatrix(m);

        // check correctness
        assertEquals(scaleX, params.getScaleX(), 0.0);
        assertEquals(scaleY, params.getScaleY(), 0.0);
        assertEquals(scaleZ, params.getScaleZ(), 0.0);
        assertEquals(skewnessXY, params.getSkewnessXY(), 0.0);
        assertEquals(skewnessXZ, params.getSkewnessXZ(), 0.0);
        assertEquals(skewnessYZ, params.getSkewnessYZ(), 0.0);

        // Force IllegalArgumentException (invalid size)
        final var badM1 = new Matrix(INHOM_COORDS + 1, INHOM_COORDS + 1);
        assertThrows(IllegalArgumentException.class, () -> params.fromMatrix(badM1));

        // Force IllegalArgumentException (non upper triangular matrix
        final var badM2 = new Matrix(INHOM_COORDS, INHOM_COORDS);
        badM2.setElementAt(1, 0, 1.0);
        assertThrows(IllegalArgumentException.class, () -> params.fromMatrix(badM2));

        // Test from matrix with threshold
        params.fromMatrix(m, threshold);

        // check correctness
        assertEquals(scaleX, params.getScaleX(), 0.0);
        assertEquals(scaleY, params.getScaleY(), 0.0);
        assertEquals(scaleZ, params.getScaleZ(), 0.0);
        assertEquals(skewnessXY, params.getSkewnessXY(), 0.0);
        assertEquals(skewnessXZ, params.getSkewnessXZ(), 0.0);
        assertEquals(skewnessYZ, params.getSkewnessYZ(), 0.0);

        // Force IllegalArgumentException (invalid size)
        assertThrows(IllegalArgumentException.class, () -> params.fromMatrix(badM1, threshold));

        // Force IllegalArgumentException (non upper triangular matrix
        badM2.setElementAt(1, 0, threshold + 1.0);
        assertThrows(IllegalArgumentException.class, () -> params.fromMatrix(badM2, threshold));

        // Force IllegalArgumentException (with negative threshold)
        assertThrows(IllegalArgumentException.class, () -> params.fromMatrix(m, -threshold));
    }

    @Test
    void serialize_whenDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var scaleX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scaleY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var scaleZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessXY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessXZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var skewnessYZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var params1 = new AffineParameters3D(scaleX, scaleY, scaleZ, skewnessXY, skewnessXZ, skewnessYZ);

        // check
        assertEquals(scaleX, params1.getScaleX(), 0.0);
        assertEquals(scaleY, params1.getScaleY(), 0.0);
        assertEquals(scaleZ, params1.getScaleZ(), 0.0);
        assertEquals(skewnessXY, params1.getSkewnessXY(), 0.0);
        assertEquals(skewnessXZ, params1.getSkewnessXZ(), 0.0);
        assertEquals(skewnessYZ, params1.getSkewnessYZ(), 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(params1);
        final var params2 = SerializationHelper.<AffineParameters3D>deserialize(bytes);

        // check
        assertEquals(params1.getScaleX(), params2.getScaleX(), 0.0);
        assertEquals(params1.getScaleY(), params2.getScaleY(), 0.0);
        assertEquals(params1.getScaleZ(), params2.getScaleZ(), 0.0);
        assertEquals(params1.getSkewnessXY(), params2.getSkewnessXY(), 0.0);
        assertEquals(params1.getSkewnessXZ(), params2.getSkewnessXZ(), 0.0);
        assertEquals(params1.getSkewnessYZ(), params2.getSkewnessYZ(), 0.0);
    }

    @Test
    void copy_whenSourceIsModified_returnsEqualIndependentInstance() {
        final var source = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        final var copy = source.copy();

        assertNotSame(source, copy);
        assertSame(AffineParameters3D.class, copy.getClass());
        assertEquals(source.getScaleX(), copy.getScaleX(), 0.0);
        assertEquals(source.getScaleY(), copy.getScaleY(), 0.0);
        assertEquals(source.getScaleZ(), copy.getScaleZ(), 0.0);
        assertEquals(source.getSkewnessXY(), copy.getSkewnessXY(), 0.0);
        assertEquals(source.getSkewnessXZ(), copy.getSkewnessXZ(), 0.0);
        assertEquals(source.getSkewnessYZ(), copy.getSkewnessYZ(), 0.0);

        final var expected = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        source.setScaleX(source.getScaleX() + 1.0);

        assertEquals(expected.getScaleX(), copy.getScaleX(), 0.0);
        assertEquals(expected.getScaleY(), copy.getScaleY(), 0.0);
        assertEquals(expected.getScaleZ(), copy.getScaleZ(), 0.0);
        assertEquals(expected.getSkewnessXY(), copy.getSkewnessXY(), 0.0);
        assertEquals(expected.getSkewnessXZ(), copy.getSkewnessXZ(), 0.0);
        assertEquals(expected.getSkewnessYZ(), copy.getSkewnessYZ(), 0.0);
        copy.setScaleX(copy.getScaleX() + 1.0);
        assertNotEquals(expected.getScaleX(), copy.getScaleX());
    }

    @Test
    void constructor_whenCopyingInstance_returnsEqualIndependentInstance() {
        final var source = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        final var copy = new AffineParameters3D(source);

        assertNotSame(source, copy);
        assertEquals(source.getScaleX(), copy.getScaleX(), 0.0);
        assertEquals(source.getScaleY(), copy.getScaleY(), 0.0);
        assertEquals(source.getScaleZ(), copy.getScaleZ(), 0.0);
        assertEquals(source.getSkewnessXY(), copy.getSkewnessXY(), 0.0);
        assertEquals(source.getSkewnessXZ(), copy.getSkewnessXZ(), 0.0);
        assertEquals(source.getSkewnessYZ(), copy.getSkewnessYZ(), 0.0);

        source.setScaleX(source.getScaleX() + 1.0);
        assertNotEquals(source.getScaleX(), copy.getScaleX());
    }

    @Test
    void constructor_whenCopiedInstanceIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new AffineParameters3D((AffineParameters3D) null));
    }

    @Test
    void copyFrom_whenSameClass_copiesState() {
        final var source = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        final var destination = new AffineParameters3D(7.0, 8.0, 9.0, 10.0, 11.0, 12.0);

        destination.copyFrom(source);

        assertEquals(source.getScaleX(), destination.getScaleX(), 0.0);
        assertEquals(source.getScaleY(), destination.getScaleY(), 0.0);
        assertEquals(source.getScaleZ(), destination.getScaleZ(), 0.0);
        assertEquals(source.getSkewnessXY(), destination.getSkewnessXY(), 0.0);
        assertEquals(source.getSkewnessXZ(), destination.getSkewnessXZ(), 0.0);
        assertEquals(source.getSkewnessYZ(), destination.getSkewnessYZ(), 0.0);
    }

    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentExceptionAndLeavesDestinationUnmodified() {
        final var destination = new AffineParameters3D(7.0, 8.0, 9.0, 10.0, 11.0, 12.0);
        final var expected = new AffineParameters3D(7.0, 8.0, 9.0, 10.0, 11.0, 12.0);
        final var other = new AffineParameters3D() {
        };

        assertThrows(IllegalArgumentException.class, () -> destination.copyFrom(other));

        assertEquals(expected.getScaleX(), destination.getScaleX(), 0.0);
    }

    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var destination = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);

        assertThrows(NullPointerException.class, () -> destination.copyFrom(null));
    }

    @Test
    void copyFrom_whenCopyingIntoItself_hasNoEffect() {
        final var instance = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        final var expected = instance.copy();

        instance.copyFrom(instance);

        assertEquals(expected.getScaleX(), instance.getScaleX(), 0.0);
        assertEquals(expected.getScaleY(), instance.getScaleY(), 0.0);
        assertEquals(expected.getScaleZ(), instance.getScaleZ(), 0.0);
        assertEquals(expected.getSkewnessXY(), instance.getSkewnessXY(), 0.0);
        assertEquals(expected.getSkewnessXZ(), instance.getSkewnessXZ(), 0.0);
        assertEquals(expected.getSkewnessYZ(), instance.getSkewnessYZ(), 0.0);
    }

    @Test
    void copyTo_whenSameClass_copiesState() {
        final var source = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        final var result = new AffineParameters3D(7.0, 8.0, 9.0, 10.0, 11.0, 12.0);

        source.copyTo(result);

        assertEquals(source.getScaleX(), result.getScaleX(), 0.0);
        assertEquals(source.getScaleY(), result.getScaleY(), 0.0);
        assertEquals(source.getScaleZ(), result.getScaleZ(), 0.0);
        assertEquals(source.getSkewnessXY(), result.getSkewnessXY(), 0.0);
        assertEquals(source.getSkewnessXZ(), result.getSkewnessXZ(), 0.0);
        assertEquals(source.getSkewnessYZ(), result.getSkewnessYZ(), 0.0);
    }

    @Test
    void copyTo_whenDifferentClass_throwsIllegalArgumentException() {
        final var source = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);
        final var result = new AffineParameters3D() {
        };

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));
    }

    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var source = new AffineParameters3D(1.0, 2.0, 3.0, 4.0, 5.0, 6.0);

        assertThrows(NullPointerException.class, () -> source.copyTo(null));
    }
}
