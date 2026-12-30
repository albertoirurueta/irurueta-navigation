/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.geodesic;

import com.irurueta.navigation.Constants;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PolygonAreaBuilderTest {

    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final double RADIUS = 1000.0;

    private static final Geodesic SPHERE = new Geodesic(RADIUS, 0.0);

    @Test
    void build_whenNoOptionsAreSet_usesDefaults() {
        final var area = PolygonArea.builder().build();

        assertSame(Geodesic.WGS84, area.getGeodesic());
        assertFalse(area.isPolyline());
        assertFalse(area.isClockwisePositive());
        assertTrue(area.isSignedArea());
        assertEquals(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, area.getMajorRadius(), 0.0);
        assertEquals(0, area.compute().getNum());
    }

    @Test
    void build_whenGeodesicIsSet_usesItsEllipsoid() {
        final var area = PolygonArea.builder().geodesic(SPHERE).signedArea(false).build();
        addSquare(area);

        final var result = area.compute();
        final var reversed = configureClockwise(area).compute();

        assertSame(SPHERE, area.getGeodesic());
        assertEquals(RADIUS, area.getMajorRadius(), 0.0);
        assertEquals(SPHERE.getEllipsoidArea(), result.getArea() + reversed.getArea(), ABSOLUTE_ERROR);
    }

    @Test
    void build_whenPolylineIsSet_doesNotComputeArea() {
        final var area = PolygonArea.builder().polyline(true).build();
        addSquare(area);

        assertTrue(area.isPolyline());
        assertTrue(Double.isNaN(area.compute().getArea()));
    }

    @Test
    void build_whenClockwisePositiveIsSet_negatesSignedArea() {
        final var area = PolygonArea.builder().clockwisePositive(true).build();
        final var other = PolygonArea.builder().build();
        addSquare(area);
        addSquare(other);

        assertTrue(area.isClockwisePositive());
        assertEquals(-other.compute().getArea(), area.compute().getArea(), 0.0);
    }

    @Test
    void build_whenSignedAreaIsDisabled_returnsRemainingArea() {
        final var area = PolygonArea.builder().clockwisePositive(true).signedArea(false).build();
        final var other = PolygonArea.builder().build();
        addSquare(area);
        addSquare(other);

        assertFalse(area.isSignedArea());
        assertEquals(Geodesic.WGS84.getEllipsoidArea() - other.compute().getArea(), area.compute().getArea(),
                1.0);
    }

    @Test
    void build_whenOptionsAreSetInDifferentOrder_returnsSameResults() {
        final var area1 = PolygonArea.builder().geodesic(SPHERE).polyline(false).clockwisePositive(true)
                .signedArea(false).build();
        final var area2 = PolygonArea.builder().signedArea(false).clockwisePositive(true).polyline(false)
                .geodesic(SPHERE).build();
        addSquare(area1);
        addSquare(area2);

        assertEquals(area1.compute().getArea(), area2.compute().getArea(), 0.0);
        assertEquals(area1.compute().getPerimeter(), area2.compute().getPerimeter(), 0.0);
    }

    @Test
    void build_whenGeodesicIsNull_throwsIllegalArgumentException() {
        final var builder = PolygonArea.builder().geodesic(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    @Test
    void setGeodesic_whenNull_throwsIllegalArgumentException() {
        final var area = PolygonArea.builder().build();

        assertThrows(IllegalArgumentException.class, () -> area.setGeodesic(null));
        assertSame(Geodesic.WGS84, area.getGeodesic());
    }

    @Test
    void setGeodesic_whenPointsWereAdded_throwsIllegalStateException() {
        final var area = PolygonArea.builder().build();
        area.addPoint(0.0, 0.0);

        assertThrows(IllegalStateException.class, () -> area.setGeodesic(SPHERE));
        assertSame(Geodesic.WGS84, area.getGeodesic());
    }

    @Test
    void setPolyline_whenPointsWereAdded_throwsIllegalStateException() {
        final var area = PolygonArea.builder().build();
        area.addPoint(0.0, 0.0);

        assertThrows(IllegalStateException.class, () -> area.setPolyline(true));
        assertFalse(area.isPolyline());
    }

    @Test
    void setOptions_whenPointsWereCleared_returnsSameResultAsNewInstance() {
        final var area = PolygonArea.builder().polyline(true).build();
        addSquare(area);
        area.clear();

        area.setGeodesic(SPHERE);
        area.setPolyline(false);
        addSquare(area);

        final var expected = PolygonArea.builder().geodesic(SPHERE).build();
        addSquare(expected);
        assertEquals(expected.compute().getArea(), area.compute().getArea(), 0.0);
        assertEquals(expected.compute().getPerimeter(), area.compute().getPerimeter(), 0.0);
    }

    private static PolygonArea configureClockwise(final PolygonArea area) {
        area.setClockwisePositive(true);
        return area;
    }

    private static void addSquare(final PolygonArea area) {
        area.addPoint(0.0, 0.0);
        area.addPoint(0.0, 1.0);
        area.addPoint(1.0, 1.0);
        area.addPoint(1.0, 0.0);
    }
}
