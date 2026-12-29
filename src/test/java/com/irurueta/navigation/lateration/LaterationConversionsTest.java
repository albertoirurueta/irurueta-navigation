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
package com.irurueta.navigation.lateration;

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Sphere;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class LaterationConversionsTest {

    private static final double RADIUS1 = 1.0;
    private static final double RADIUS2 = 2.0;

    @Test
    void toCircles_whenValidPositionsAndDistances_centersAndRadiiReturnSameValues() {
        final var positions = new Point2D[]{new InhomogeneousPoint2D(1.0, 2.0), new InhomogeneousPoint2D(3.0, 4.0)};
        final var distances = new double[]{RADIUS1, RADIUS2};

        final var circles = LaterationConversions.toCircles(positions, distances);

        assertEquals(positions.length, circles.length);
        assertArrayEquals(positions, LaterationConversions.centers(circles));
        assertArrayEquals(distances, LaterationConversions.radii(circles));
    }

    @Test
    void toSpheres_whenValidPositionsAndDistances_centersAndRadiiReturnSameValues() {
        final var positions = new Point3D[]{
            new InhomogeneousPoint3D(1.0, 2.0, 3.0), new InhomogeneousPoint3D(4.0, 5.0, 6.0)};
        final var distances = new double[]{RADIUS1, RADIUS2};

        final var spheres = LaterationConversions.toSpheres(positions, distances);

        assertEquals(positions.length, spheres.length);
        assertArrayEquals(positions, LaterationConversions.centers(spheres));
        assertArrayEquals(distances, LaterationConversions.radii(spheres));
    }

    @Test
    void centers_whenSpheresAreEmpty_returnsEmptyArrayLikeRadii() {
        assertEquals(0, LaterationConversions.centers(new Sphere[0]).length);
        assertEquals(0, LaterationConversions.radii(new Sphere[0]).length);
    }

    @Test
    void checkShapes_whenNullOrTooShort_throwsIllegalArgumentException() {
        final var shapes = new Object[2];

        assertDoesNotThrow(() -> LaterationConversions.checkShapes(shapes, 2));
        assertThrows(IllegalArgumentException.class, () -> LaterationConversions.checkShapes(null, 2));
        assertThrows(IllegalArgumentException.class, () -> LaterationConversions.checkShapes(shapes, 3));
    }

    @Test
    void checkShapesAndStandardDeviations_whenInvalid_throwsIllegalArgumentException() {
        final var shapes = new Object[2];

        assertDoesNotThrow(
                () -> LaterationConversions.checkShapesAndStandardDeviations(shapes, new double[2], 2));
        assertThrows(IllegalArgumentException.class,
                () -> LaterationConversions.checkShapesAndStandardDeviations(null, new double[2], 2));
        assertThrows(IllegalArgumentException.class,
                () -> LaterationConversions.checkShapesAndStandardDeviations(shapes, null, 2));
        assertThrows(IllegalArgumentException.class,
                () -> LaterationConversions.checkShapesAndStandardDeviations(shapes, new double[1], 2));
    }

    @Test
    void checkAndFixDistances_whenDistanceIsTooSmall_replacesIt() {
        final var distances = new double[]{0.0, RADIUS2};

        LaterationConversions.checkAndFixDistances(new Object[2], distances, 2, RADIUS1);

        assertArrayEquals(new double[]{RADIUS1, RADIUS2}, distances);
    }

    @Test
    void checkAndFixDistances_whenInvalid_throwsIllegalArgumentException() {
        final var positions = new Object[2];
        final var distances = new double[2];

        assertThrows(IllegalArgumentException.class,
                () -> LaterationConversions.checkAndFixDistances(null, distances, 2, RADIUS1));
        assertThrows(IllegalArgumentException.class,
                () -> LaterationConversions.checkAndFixDistances(positions, null, 2, RADIUS1));
        assertThrows(IllegalArgumentException.class,
                () -> LaterationConversions.checkAndFixDistances(positions, distances, 3, RADIUS1));
        assertThrows(IllegalArgumentException.class,
                () -> LaterationConversions.checkAndFixDistances(positions, new double[3], 2, RADIUS1));
    }
}
