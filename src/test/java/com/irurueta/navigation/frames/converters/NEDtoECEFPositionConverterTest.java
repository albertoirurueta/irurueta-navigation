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
package com.irurueta.navigation.frames.converters;

import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.ECEFVelocity;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.geodesic.Constants;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link NEDtoECEFPositionConverter}.
 */
class NEDtoECEFPositionConverterTest {

    /**
     * Maximum absolute latitude expressed in degrees.
     */
    private static final double MAX_LATITUDE_DEGREES = 90.0;

    /**
     * Maximum absolute longitude expressed in degrees.
     */
    private static final double MAX_LONGITUDE_DEGREES = 180.0;

    /**
     * Minimum height expressed in meters.
     */
    private static final double MIN_HEIGHT = -1000.0;

    /**
     * Maximum height expressed in meters.
     */
    private static final double MAX_HEIGHT = 10000.0;

    /**
     * Polar radius of WGS84 ellipsoid expressed in meters.
     */
    private static final double POLAR_RADIUS = 6356752.314;

    /**
     * One millimeter expressed in meters.
     */
    private static final double MILLIMETER = 1e-3;

    /**
     * Number of random positions.
     */
    private static final int TIMES = 10000;

    /**
     * Checks that constants match the WGS84 ones.
     */
    @Test
    void constants_whenRead_matchWgs84() {
        assertEquals(Constants.EARTH_EQUATORIAL_RADIUS_WGS84,
                NEDtoECEFPositionConverter.EARTH_EQUATORIAL_RADIUS_WGS84, 0.0);
        assertEquals(Constants.EARTH_ECCENTRICITY, NEDtoECEFPositionConverter.EARTH_ECCENTRICITY, 0.0);
    }

    /**
     * Checks that the instance and static methods give the same result.
     */
    @Test
    void convert_whenAnyOverload_returnsSameResult() {
        final var randomizer = new UniformRandomizer();
        final var latitude = randomLatitude(randomizer);
        final var longitude = randomLongitude(randomizer);
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);
        final var source = new NEDPosition(latitude, longitude, height);
        final var converter = new NEDtoECEFPositionConverter();

        final var result1 = new ECEFPosition();
        converter.convert(source, result1);
        final var result2 = new ECEFPosition();
        converter.convert(latitude, longitude, height, result2);
        final var result3 = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(source, result3);
        final var result4 = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(latitude, longitude, height, result4);

        assertEquals(result1, result2);
        assertEquals(result1, result3);
        assertEquals(result1, result4);
    }

    /**
     * Checks that random positions equal exactly those of the position and velocity converter.
     */
    @Test
    void convertNEDtoECEF_whenRandomPositions_equalsPositionVelocityConverter() {
        final var randomizer = new UniformRandomizer();
        final var expected = new ECEFPosition();
        final var velocity = new ECEFVelocity();
        final var result = new ECEFPosition();
        for (var t = 0; t < TIMES; t++) {
            final var latitude = randomLatitude(randomizer);
            final var longitude = randomLongitude(randomizer);
            final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

            NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(latitude, longitude, height, 0.0, 0.0, 0.0,
                    expected, velocity);
            NEDtoECEFPositionConverter.convertNEDtoECEF(latitude, longitude, height, result);

            assertEquals(expected.getX(), result.getX(), 0.0);
            assertEquals(expected.getY(), result.getY(), 0.0);
            assertEquals(expected.getZ(), result.getZ(), 0.0);
        }
    }

    /**
     * Checks the position at latitude, longitude and height zero.
     */
    @Test
    void convertNEDtoECEF_whenOrigin_returnsEquatorialRadiusOnXAxis() {
        final var result = new ECEFPosition();

        NEDtoECEFPositionConverter.convertNEDtoECEF(0.0, 0.0, 0.0, result);

        assertEquals(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, result.getX(), 0.0);
        assertEquals(0.0, result.getY(), 0.0);
        assertEquals(0.0, result.getZ(), 0.0);
    }

    /**
     * Checks the position at the poles.
     *
     * @param sign hemisphere of the pole.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-1.0, 1.0})
    void convertNEDtoECEF_whenPole_returnsPolarRadiusOnZAxis(final double sign) {
        final var longitude = randomLongitude(new UniformRandomizer());
        final var result = new ECEFPosition();

        NEDtoECEFPositionConverter.convertNEDtoECEF(sign * Math.PI / 2.0, longitude, 0.0, result);

        assertEquals(0.0, result.getX(), MILLIMETER);
        assertEquals(0.0, result.getY(), MILLIMETER);
        assertEquals(sign * POLAR_RADIUS, result.getZ(), MILLIMETER);
    }

    /**
     * Checks that conversions create no object.
     */
    @Test
    void convert_whenCalledRepeatedly_allocatesNothing() {
        final var converter = new NEDtoECEFPositionConverter();
        final var source = new NEDPosition(Math.toRadians(41.4), Math.toRadians(2.2), MAX_HEIGHT);
        final var destination = new ECEFPosition();

        AllocationMeasurer.assertNoAllocationPerCall(() -> converter.convert(source, destination));
        AllocationMeasurer.assertNoAllocationPerCall(() -> converter.convert(source.getLatitude(),
                source.getLongitude(), source.getHeight(), destination));
        AllocationMeasurer.assertNoAllocationPerCall(
                () -> NEDtoECEFPositionConverter.convertNEDtoECEF(source, destination));
    }

    /**
     * Checks that the allocation measurement does detect a call that allocates.
     */
    @Test
    void measureAllocatedBytes_whenCallAllocates_detectsIt() {
        final var holder = new Object[1];

        final var allocated = AllocationMeasurer.measureAllocatedBytes(() -> holder[0] = new ECEFPosition());

        assertTrue(allocated >= AllocationMeasurer.CALLS);
    }

    /**
     * Gets a random latitude.
     *
     * @param randomizer random generator.
     * @return latitude expressed in radians.
     */
    private static double randomLatitude(final UniformRandomizer randomizer) {
        return Math.toRadians(randomizer.nextDouble(-MAX_LATITUDE_DEGREES, MAX_LATITUDE_DEGREES));
    }

    /**
     * Gets a random longitude.
     *
     * @param randomizer random generator.
     * @return longitude expressed in radians.
     */
    private static double randomLongitude(final UniformRandomizer randomizer) {
        return Math.toRadians(randomizer.nextDouble(-MAX_LONGITUDE_DEGREES, MAX_LONGITUDE_DEGREES));
    }
}
