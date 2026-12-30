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

import com.irurueta.navigation.Constants;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link ECEFtoNEDPositionConverter}.
 */
class ECEFtoNEDPositionConverterTest {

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
     * Polar radius of WGS84 ellipsoid expressed in meters, rounded to millimeters.
     */
    private static final double POLAR_RADIUS = 6356752.314;

    /**
     * Distance to the center of the Earth, expressed in meters, below which the solution may not be valid.
     */
    private static final double INVALID_REGION_RADIUS = 43000.0;

    /**
     * One millimeter expressed in meters.
     */
    private static final double MILLIMETER = 1e-3;

    /**
     * Accepted error for angles expressed in radians.
     */
    private static final double ANGLE_ERROR = 1e-12;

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
                ECEFtoNEDPositionConverter.EARTH_EQUATORIAL_RADIUS_WGS84, 0.0);
        assertEquals(Constants.EARTH_ECCENTRICITY_WGS84, ECEFtoNEDPositionConverter.EARTH_ECCENTRICITY_WGS84, 0.0);
    }

    /**
     * Checks that the instance and static methods give the same result.
     */
    @Test
    void convert_whenAnyOverload_returnsSameResult() {
        final var source = randomEcefPosition(new UniformRandomizer(), 1.0);
        final var converter = new ECEFtoNEDPositionConverter();

        final var result1 = new NEDPosition();
        converter.convert(source, result1);
        final var result2 = new NEDPosition();
        converter.convert(source.getX(), source.getY(), source.getZ(), result2);
        final var result3 = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(source, result3);
        final var result4 = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(source.getX(), source.getY(), source.getZ(), result4);

        assertEquals(result1, result2);
        assertEquals(result1, result3);
        assertEquals(result1, result4);
    }

    /**
     * Checks that random positions of both hemispheres equal exactly those of the reference formulas.
     */
    @Test
    void convertECEFtoNED_whenRandomPositions_equalsReferenceFormulas() {
        final var randomizer = new UniformRandomizer();
        final var result = new NEDPosition();
        for (var t = 0; t < TIMES; t++) {
            final var source = randomEcefPosition(randomizer, t % 2 == 0 ? 1.0 : -1.0);

            final var expected = ReferencePositionFormulas.ecefToNed(source.getX(), source.getY(), source.getZ());
            ECEFtoNEDPositionConverter.convertECEFtoNED(source, result);

            assertEquals(expected[0], result.getLatitude(), 0.0);
            assertEquals(expected[1], result.getLongitude(), 0.0);
            assertEquals(expected[2], result.getHeight(), 0.0);
        }
    }

    /**
     * Checks points on the polar axis, including negative zeros and distances too small to be meaningful.
     *
     * @param x x coordinate, a positive or negative zero or a tiny value.
     * @param y y coordinate, a positive or negative zero or a tiny value.
     * @param z z coordinate.
     */
    @ParameterizedTest
    @CsvSource({
            "0.0, 0.0, 6357000.0",
            "0.0, 0.0, -6357000.0",
            "-0.0, -0.0, 6357000.0",
            "-0.0, -0.0, -6357000.0",
            "-0.0, 0.0, 1000.0",
            "0.0, -0.0, -1000.0",
            "1e-31, 0.0, 6357000.0",
            "1e-45, -1e-45, -6357000.0",
            "0.0, 1e-50, 6357000.0",
            "-1e-150, 0.0, -6357000.0"
    })
    void convertECEFtoNED_whenOnPolarAxis_returnsPole(final double x, final double y, final double z) {
        final var result = new NEDPosition();

        ECEFtoNEDPositionConverter.convertECEFtoNED(x, y, z, result);

        assertEquals(Math.copySign(Math.PI / 2.0, z), result.getLatitude(), 0.0);
        assertTrue(Double.isFinite(result.getLongitude()));
        assertEquals(Math.abs(z) - POLAR_RADIUS, result.getHeight(), MILLIMETER);
    }

    /**
     * Checks that the center of the Earth gives a finite position converting back to the center.
     *
     * @param z a positive or negative zero.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, -0.0})
    void convertECEFtoNED_whenEarthCenter_returnsFinitePositionConvertingBack(final double z) {
        final var result = new NEDPosition();
        final var back = new ECEFPosition();

        ECEFtoNEDPositionConverter.convertECEFtoNED(0.0, 0.0, z, result);
        NEDtoECEFPositionConverter.convertNEDtoECEF(result, back);

        assertTrue(Double.isFinite(result.getLatitude()));
        assertTrue(Double.isFinite(result.getLongitude()));
        assertTrue(Double.isFinite(result.getHeight()));
        assertEquals(0.0, back.getX(), MILLIMETER);
        assertEquals(0.0, back.getY(), MILLIMETER);
        assertEquals(0.0, back.getZ(), MILLIMETER);
    }

    /**
     * Checks that positions farther than 43 km from the center of the Earth are finite, as documented.
     */
    @Test
    void convertECEFtoNED_whenOutsideInvalidRegion_returnsFinitePosition() {
        final var randomizer = new UniformRandomizer();
        final var result = new NEDPosition();
        for (var t = 0; t < TIMES; t++) {
            final var angle = randomizer.nextDouble(-Math.PI, Math.PI);
            final var longitude = randomizer.nextDouble(-Math.PI, Math.PI);
            final var distance = randomizer.nextDouble(INVALID_REGION_RADIUS, 2.0 * INVALID_REGION_RADIUS);

            ECEFtoNEDPositionConverter.convertECEFtoNED(distance * Math.cos(angle) * Math.cos(longitude),
                    distance * Math.cos(angle) * Math.sin(longitude), distance * Math.sin(angle), result);

            assertTrue(Double.isFinite(result.getLatitude()));
            assertTrue(Double.isFinite(result.getLongitude()));
            assertTrue(Double.isFinite(result.getHeight()));
        }
    }

    /**
     * Checks a point of the equator with z equal to zero.
     */
    @Test
    void convertECEFtoNED_whenEquator_returnsZeroLatitude() {
        final var result = new NEDPosition();

        ECEFtoNEDPositionConverter.convertECEFtoNED(0.0, Constants.EARTH_EQUATORIAL_RADIUS_WGS84, 0.0, result);

        assertEquals(0.0, result.getLatitude(), ANGLE_ERROR);
        assertEquals(Math.PI / 2.0, result.getLongitude(), ANGLE_ERROR);
        assertEquals(0.0, result.getHeight(), MILLIMETER);
    }

    /**
     * Checks that the reference point at latitude, longitude and height zero is obtained.
     */
    @Test
    void convertECEFtoNED_whenEquatorialReferencePoint_returnsOrigin() {
        final var result = new NEDPosition();

        ECEFtoNEDPositionConverter.convertECEFtoNED(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, 0.0, 0.0, result);

        assertEquals(0.0, result.getLatitude(), ANGLE_ERROR);
        assertEquals(0.0, result.getLongitude(), ANGLE_ERROR);
        assertEquals(0.0, result.getHeight(), MILLIMETER);
    }

    /**
     * Checks that the reference point at the north pole is obtained.
     */
    @Test
    void convertECEFtoNED_whenPolarReferencePoint_returnsNorthPole() {
        final var result = new NEDPosition();

        ECEFtoNEDPositionConverter.convertECEFtoNED(0.0, 0.0, POLAR_RADIUS, result);

        assertEquals(Math.PI / 2.0, result.getLatitude(), ANGLE_ERROR);
        assertTrue(Double.isFinite(result.getLongitude()));
        assertEquals(0.0, result.getHeight(), MILLIMETER);
    }

    /**
     * Checks that a round trip from geodetic to ECEF and back returns the same point to under one millimeter.
     *
     * @param latitudeDegrees latitude expressed in degrees.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, 45.0, -45.0, 80.0, -80.0, 90.0, -90.0})
    void convertECEFtoNED_whenRoundTrip_returnsSamePosition(final double latitudeDegrees) {
        final var longitudesDegrees = new double[]{-180.0, -135.0, -90.0, -45.0, 0.0, 30.0, 90.0, 135.0, 180.0};
        final var heights = new double[]{MIN_HEIGHT, 0.0, 1000.0, MAX_HEIGHT};
        final var latitude = Math.toRadians(latitudeDegrees);
        final var pole = Math.abs(latitudeDegrees) == MAX_LATITUDE_DEGREES;
        final var ecef = new ECEFPosition();
        final var result = new NEDPosition();

        for (final var longitudeDegrees : longitudesDegrees) {
            final var longitude = Math.toRadians(longitudeDegrees);
            for (final var height : heights) {
                NEDtoECEFPositionConverter.convertNEDtoECEF(latitude, longitude, height, ecef);
                ECEFtoNEDPositionConverter.convertECEFtoNED(ecef, result);

                assertEquals(0.0, (result.getLatitude() - latitude)
                        * Constants.EARTH_EQUATORIAL_RADIUS_WGS84, MILLIMETER);
                assertEquals(height, result.getHeight(), MILLIMETER);
                assertTrue(Double.isFinite(result.getLongitude()));
                if (!pole) {
                    final var longitudeError = Math.IEEEremainder(result.getLongitude() - longitude, 2.0 * Math.PI);
                    assertEquals(0.0, longitudeError * Math.hypot(ecef.getX(), ecef.getY()), MILLIMETER);
                }
            }
        }
    }

    /**
     * Checks that conversions create no object, both off and on the polar axis.
     */
    @Test
    void convert_whenCalledRepeatedly_allocatesNothing() {
        final var converter = new ECEFtoNEDPositionConverter();
        final var source = randomEcefPosition(new UniformRandomizer(), 1.0);
        final var axisSource = new ECEFPosition(0.0, 0.0, POLAR_RADIUS);
        final var destination = new NEDPosition();

        AllocationMeasurer.assertNoAllocationPerCall(() -> converter.convert(source, destination));
        AllocationMeasurer.assertNoAllocationPerCall(
                () -> converter.convert(source.getX(), source.getY(), source.getZ(), destination));
        AllocationMeasurer.assertNoAllocationPerCall(
                () -> ECEFtoNEDPositionConverter.convertECEFtoNED(source, destination));
        AllocationMeasurer.assertNoAllocationPerCall(() -> converter.convert(axisSource, destination));
    }

    /**
     * Gets a random position of a hemisphere resolved on ECEF frame.
     *
     * @param randomizer random generator.
     * @param hemisphere 1.0 for the northern hemisphere, -1.0 for the southern one.
     * @return position resolved on ECEF frame.
     */
    private static ECEFPosition randomEcefPosition(final UniformRandomizer randomizer, final double hemisphere) {
        final var latitude = hemisphere
                * Math.toRadians(randomizer.nextDouble(0.0, MAX_LATITUDE_DEGREES));
        final var longitude = Math.toRadians(
                randomizer.nextDouble(-MAX_LONGITUDE_DEGREES, MAX_LONGITUDE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);
        final var result = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(latitude, longitude, height, result);
        return result;
    }
}
