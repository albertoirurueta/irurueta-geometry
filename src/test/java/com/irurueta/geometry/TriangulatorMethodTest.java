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

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

class TriangulatorMethodTest {

    @Test
    void values_whenChecked_returnsExpectedOrder() {
        assertArrayEquals(new TriangulatorMethod[]{
                TriangulatorMethod.VAN_GOGH_TRIANGULATOR,
                TriangulatorMethod.DELAUNAY_TRIANGULATOR,
                TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR,
                TriangulatorMethod.CONVEX_HULL_TRIANGULATOR,
                TriangulatorMethod.ALPHA_SHAPE_TRIANGULATOR,
                TriangulatorMethod.COCONE_TRIANGULATOR,
                TriangulatorMethod.AUTOMATIC_TRIANGULATOR}, TriangulatorMethod.values());
        assertEquals(0, TriangulatorMethod.VAN_GOGH_TRIANGULATOR.ordinal());
    }

    @Test
    void valueOf_whenValidName_returnsExpectedValue() {
        assertEquals(TriangulatorMethod.VAN_GOGH_TRIANGULATOR, TriangulatorMethod.valueOf("VAN_GOGH_TRIANGULATOR"));
        assertEquals(TriangulatorMethod.DELAUNAY_TRIANGULATOR, TriangulatorMethod.valueOf("DELAUNAY_TRIANGULATOR"));
        assertEquals(TriangulatorMethod.CONSTRAINED_DELAUNAY_TRIANGULATOR,
                TriangulatorMethod.valueOf("CONSTRAINED_DELAUNAY_TRIANGULATOR"));
        assertEquals(TriangulatorMethod.CONVEX_HULL_TRIANGULATOR,
                TriangulatorMethod.valueOf("CONVEX_HULL_TRIANGULATOR"));
        assertEquals(TriangulatorMethod.ALPHA_SHAPE_TRIANGULATOR,
                TriangulatorMethod.valueOf("ALPHA_SHAPE_TRIANGULATOR"));
        assertEquals(TriangulatorMethod.COCONE_TRIANGULATOR, TriangulatorMethod.valueOf("COCONE_TRIANGULATOR"));
        assertEquals(TriangulatorMethod.AUTOMATIC_TRIANGULATOR,
                TriangulatorMethod.valueOf("AUTOMATIC_TRIANGULATOR"));
    }
}
