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
package com.irurueta.navigation.geodesic;

import com.irurueta.navigation.frames.NEDPosition;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for the path length, perimeter and area methods of {@link Geodesic}.
 */
class GeodesicPathTest {

    /**
     * Maximum relative error between both traversal directions.
     */
    private static final double RELATIVE_ERROR = 1e-9;

    /**
     * Latitudes of the vertices of a counter-clockwise polygon (degrees).
     */
    private static final double[] LATITUDES = {41.3851, 48.8566, 51.5074, 40.4168};

    /**
     * Longitudes of the vertices of a counter-clockwise polygon (degrees).
     */
    private static final double[] LONGITUDES = {2.1734, 2.3522, -0.1278, -3.7038};

    /**
     * Height given to positions, which must be ignored (meters).
     */
    private static final double HEIGHT = 1234.5;

    /**
     * Equatorial radius of an ellipsoid other than WGS84 (meters).
     */
    private static final double OTHER_RADIUS = 6378388.0;

    /**
     * Flattening of an ellipsoid other than WGS84.
     */
    private static final double OTHER_FLATTENING = 1.0 / 297.0;

    /**
     * The length of a path matches the perimeter of a polyline.
     */
    @Test
    void pathLength_whenSeveralPoints_matchesPolygonAreaPolyline() {
        final var latitudes = toRadians(LATITUDES);
        final var longitudes = toRadians(LONGITUDES);

        for (final var geodesic : geodesics()) {
            final var expected = polygonArea(geodesic, latitudes, longitudes, true).getPerimeter();

            assertEquals(expected, geodesic.pathLength(latitudes, longitudes), 0.0);
            assertEquals(expected, geodesic.pathLength(positions(latitudes, longitudes)), 0.0);
        }
    }

    /**
     * The perimeter matches the one of a polygon.
     */
    @Test
    void perimeter_whenSeveralPoints_matchesPolygonArea() {
        final var latitudes = toRadians(LATITUDES);
        final var longitudes = toRadians(LONGITUDES);

        for (final var geodesic : geodesics()) {
            final var expected = polygonArea(geodesic, latitudes, longitudes, false).getPerimeter();

            assertEquals(expected, geodesic.perimeter(latitudes, longitudes), 0.0);
            assertEquals(expected, geodesic.perimeter(positions(latitudes, longitudes)), 0.0);
            assertTrue(expected > geodesic.pathLength(latitudes, longitudes));
        }
    }

    /**
     * The area matches the one of a polygon.
     */
    @Test
    void area_whenSeveralPoints_matchesPolygonArea() {
        final var latitudes = toRadians(LATITUDES);
        final var longitudes = toRadians(LONGITUDES);

        for (final var geodesic : geodesics()) {
            final var expected = polygonArea(geodesic, latitudes, longitudes, false).getArea();

            assertEquals(expected, geodesic.area(latitudes, longitudes), 0.0);
            assertEquals(expected, geodesic.area(positions(latitudes, longitudes)), 0.0);
        }
    }

    /**
     * The area is positive for counter-clockwise polygons and negative for clockwise ones.
     */
    @Test
    void area_whenTraversalIsReversed_changesSign() {
        final var latitudes = toRadians(LATITUDES);
        final var longitudes = toRadians(LONGITUDES);
        final var reversedLatitudes = reverse(latitudes);
        final var reversedLongitudes = reverse(longitudes);
        final var geodesic = Geodesic.WGS84;

        final var area = geodesic.area(latitudes, longitudes);
        final var reversedArea = geodesic.area(reversedLatitudes, reversedLongitudes);
        final var perimeter = geodesic.perimeter(latitudes, longitudes);

        assertTrue(area > 0.0);
        assertEquals(-area, reversedArea, area * RELATIVE_ERROR);
        assertEquals(perimeter, geodesic.perimeter(reversedLatitudes, reversedLongitudes),
                perimeter * RELATIVE_ERROR);
    }

    /**
     * Without points all results are zero.
     */
    @Test
    void pathLength_whenNoPoints_returnsZero() {
        assertAllZero(new double[0], new double[0]);
    }

    /**
     * With a single point all results are zero.
     */
    @Test
    void pathLength_whenOnePoint_returnsZero() {
        assertAllZero(new double[]{0.5}, new double[]{0.25});
    }

    /**
     * With two points the path is the distance between them and the polygon goes there and back.
     */
    @Test
    void perimeter_whenTwoPoints_returnsTwiceTheDistance() {
        final var latitudes = new double[]{0.5, 0.6};
        final var longitudes = new double[]{0.25, 0.35};
        final var geodesic = Geodesic.WGS84;
        final var distance = geodesic.distance(latitudes[0], longitudes[0], latitudes[1], longitudes[1]);

        assertEquals(distance, geodesic.pathLength(latitudes, longitudes), 1e-6);
        assertEquals(2.0 * distance, geodesic.perimeter(latitudes, longitudes), 1e-6);
        assertEquals(0.0, geodesic.area(latitudes, longitudes), 1e-3);
    }

    /**
     * Arrays of different length are rejected.
     */
    @Test
    void pathLength_whenArraysHaveDifferentLength_throwsIllegalArgumentException() {
        assertRejected(new double[]{0.1, 0.2}, new double[]{0.1});
        assertRejected(new double[]{0.1}, new double[]{0.1, 0.2});
    }

    /**
     * Latitudes out of range and non-finite coordinates are rejected, even for a single point.
     */
    @Test
    void area_whenCoordinatesAreInvalid_throwsIllegalArgumentException() {
        final var invalidLatitudes = new double[]{
                Math.nextUp(Math.PI / 2.0), -2.0, Double.NaN, Double.POSITIVE_INFINITY};
        for (final var latitude : invalidLatitudes) {
            assertInvalidPoint(latitude, 0.0);
        }
        for (final var longitude : new double[]{Double.NaN, Double.NEGATIVE_INFINITY}) {
            assertInvalidPoint(0.0, longitude);
        }
    }

    /**
     * Checks that all methods reject a point, both alone and after a valid one.
     *
     * @param latitude  latitude of the invalid point (radians).
     * @param longitude longitude of the invalid point (radians).
     */
    private static void assertInvalidPoint(final double latitude, final double longitude) {
        assertRejected(new double[]{latitude}, new double[]{longitude});
        assertRejected(new double[]{0.1, latitude}, new double[]{0.1, longitude});

        final var positions = positions(new double[]{0.1, latitude}, new double[]{0.1, longitude});
        final var geodesic = Geodesic.WGS84;
        assertThrowsIllegalArgument(
                () -> geodesic.pathLength(positions),
                () -> geodesic.perimeter(positions),
                () -> geodesic.area(positions));
    }

    /**
     * Checks that all methods taking arrays reject them.
     *
     * @param latitudes  latitudes (radians).
     * @param longitudes longitudes (radians).
     */
    private static void assertRejected(final double[] latitudes, final double[] longitudes) {
        final var geodesic = Geodesic.WGS84;
        assertThrowsIllegalArgument(
                () -> geodesic.pathLength(latitudes, longitudes),
                () -> geodesic.perimeter(latitudes, longitudes),
                () -> geodesic.area(latitudes, longitudes));
    }

    /**
     * Checks that every call throws {@link IllegalArgumentException}.
     *
     * @param calls calls to check.
     */
    private static void assertThrowsIllegalArgument(final Executable... calls) {
        assertAll(Arrays.stream(calls)
                .map(call -> () -> assertThrows(IllegalArgumentException.class, call)));
    }

    /**
     * Checks that all results are zero.
     *
     * @param latitudes  latitudes (radians).
     * @param longitudes longitudes (radians).
     */
    private static void assertAllZero(final double[] latitudes, final double[] longitudes) {
        final var geodesic = Geodesic.WGS84;
        final var positions = positions(latitudes, longitudes);

        assertEquals(0.0, geodesic.pathLength(latitudes, longitudes), 0.0);
        assertEquals(0.0, geodesic.pathLength(positions), 0.0);
        assertEquals(0.0, geodesic.perimeter(latitudes, longitudes), 0.0);
        assertEquals(0.0, geodesic.perimeter(positions), 0.0);
        assertEquals(0.0, geodesic.area(latitudes, longitudes), 0.0);
        assertEquals(0.0, geodesic.area(positions), 0.0);
    }

    /**
     * Gets the ellipsoids to be tested.
     *
     * @return WGS84 and another ellipsoid.
     */
    private static List<Geodesic> geodesics() {
        return List.of(Geodesic.WGS84, new Geodesic(OTHER_RADIUS, OTHER_FLATTENING));
    }

    /**
     * Accumulates points into a {@link PolygonArea}.
     *
     * @param geodesic   geodesic to be used.
     * @param latitudes  latitudes (radians).
     * @param longitudes longitudes (radians).
     * @param polyline   whether points define a polyline.
     * @return the results.
     */
    private static PolygonResult polygonArea(
            final Geodesic geodesic, final double[] latitudes, final double[] longitudes, final boolean polyline) {
        final var polygon = PolygonArea.builder()
                .geodesic(geodesic)
                .polyline(polyline)
                .build();
        for (var i = 0; i < latitudes.length; i++) {
            polygon.addPoint(Math.toDegrees(latitudes[i]), Math.toDegrees(longitudes[i]));
        }
        return polygon.compute();
    }

    /**
     * Builds positions at a non-zero height.
     *
     * @param latitudes  latitudes (radians).
     * @param longitudes longitudes (radians).
     * @return positions.
     */
    private static List<NEDPosition> positions(final double[] latitudes, final double[] longitudes) {
        final var result = new ArrayList<NEDPosition>();
        for (var i = 0; i < latitudes.length; i++) {
            result.add(new NEDPosition(latitudes[i], longitudes[i], HEIGHT));
        }
        return result;
    }

    /**
     * Converts angles to radians.
     *
     * @param degrees angles (degrees).
     * @return angles (radians).
     */
    private static double[] toRadians(final double[] degrees) {
        return Arrays.stream(degrees).map(Math::toRadians).toArray();
    }

    /**
     * Reverses the order of some values.
     *
     * @param values values.
     * @return a reversed copy.
     */
    private static double[] reverse(final double[] values) {
        final var result = new double[values.length];
        for (var i = 0; i < values.length; i++) {
            result[i] = values[values.length - 1 - i];
        }
        return result;
    }
}
