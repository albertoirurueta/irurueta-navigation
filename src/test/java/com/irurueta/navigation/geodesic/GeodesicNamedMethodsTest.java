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
import com.irurueta.units.Angle;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests for the named distance, azimuth and destination methods of {@link Geodesic}.
 */
class GeodesicNamedMethodsTest {

    /**
     * Seed of the random points, so that failures can be reproduced.
     */
    private static final long SEED = 47L;

    /**
     * Number of random points compared on each ellipsoid.
     */
    private static final int RANDOM_POINTS = 1000;

    /**
     * Maximum error of angles converted through radians (degrees).
     */
    private static final double ANGLE_ERROR = 1e-9;

    /**
     * Maximum error of distances computed from converted inputs (meters).
     */
    private static final double DISTANCE_ERROR = 1e-6;

    /**
     * Maximum latitude (radians).
     */
    private static final double HALF_PI = Math.PI / 2.0;

    /**
     * Latitude of the fixed start point (degrees).
     */
    private static final double LAT1 = 41.3851;

    /**
     * Longitude of the fixed start point (degrees).
     */
    private static final double LON1 = 2.1734;

    /**
     * Latitude of the fixed end point (degrees).
     */
    private static final double LAT2 = 48.8566;

    /**
     * Longitude of the fixed end point (degrees).
     */
    private static final double LON2 = 2.3522;

    /**
     * Fixed azimuth (degrees).
     */
    private static final double AZIMUTH = 33.5;

    /**
     * Fixed distance (meters).
     */
    private static final double DISTANCE = 831000.5;

    /**
     * Equatorial radius of an ellipsoid other than WGS84 (meters).
     */
    private static final double OTHER_RADIUS = 6378388.0;

    /**
     * Flattening of an ellipsoid other than WGS84.
     */
    private static final double OTHER_FLATTENING = 1.0 / 297.0;

    /**
     * Named methods with radians return the same values as inverse in degrees.
     */
    @Test
    void distance_whenRadians_returnsSameValuesAsInverseInDegrees() {
        for (final var geodesic : geodesics()) {
            for (final var point : points()) {
                final var lat1 = Math.toRadians(point[0]);
                final var lon1 = Math.toRadians(point[1]);
                final var lat2 = Math.toRadians(point[2]);
                final var lon2 = Math.toRadians(point[3]);
                final var expected = geodesic.inverse(Math.toDegrees(lat1), Math.toDegrees(lon1),
                        Math.toDegrees(lat2), Math.toDegrees(lon2));

                assertEquals(expected.getS12(), geodesic.distance(lat1, lon1, lat2, lon2), 0.0);
                assertEquals(Math.toRadians(expected.getAzi1()),
                        geodesic.initialAzimuth(lat1, lon1, lat2, lon2), 0.0);
                assertEquals(Math.toRadians(expected.getAzi2()),
                        geodesic.finalAzimuth(lat1, lon1, lat2, lon2), 0.0);
            }
        }
    }

    /**
     * Angles in degrees reach the solver unchanged, so results are identical to those of inverse.
     */
    @Test
    void distance_whenAnglesInDegrees_returnsExactlyTheSameValuesAsInverse() {
        for (final var geodesic : geodesics()) {
            for (final var point : points()) {
                final var lat1 = degrees(point[0]);
                final var lon1 = degrees(point[1]);
                final var lat2 = degrees(point[2]);
                final var lon2 = degrees(point[3]);
                final var expected = geodesic.inverse(point[0], point[1], point[2], point[3]);

                final var distance = geodesic.distance(lat1, lon1, lat2, lon2);
                final var initial = geodesic.initialAzimuth(lat1, lon1, lat2, lon2);
                final var last = geodesic.finalAzimuth(lat1, lon1, lat2, lon2);

                assertEquals(expected.getS12(), distance.getValue().doubleValue(), 0.0);
                assertEquals(DistanceUnit.METER, distance.getUnit());
                assertEquals(Math.toRadians(expected.getAzi1()), initial.getValue().doubleValue(), 0.0);
                assertEquals(AngleUnit.RADIANS, initial.getUnit());
                assertEquals(Math.toRadians(expected.getAzi2()), last.getValue().doubleValue(), 0.0);
                assertEquals(AngleUnit.RADIANS, last.getUnit());
            }
        }
    }

    /**
     * Angles in radians return the same values as the double methods.
     */
    @Test
    void distance_whenAnglesInRadians_returnsSameValuesAsDoubleMethods() {
        final var lat1 = Math.toRadians(LAT1);
        final var lon1 = Math.toRadians(LON1);
        final var lat2 = Math.toRadians(LAT2);
        final var lon2 = Math.toRadians(LON2);

        assertEquals(Geodesic.WGS84.distance(lat1, lon1, lat2, lon2),
                Geodesic.WGS84.distance(radians(lat1), radians(lon1), radians(lat2), radians(lon2))
                        .getValue().doubleValue(), 0.0);
    }

    /**
     * Result variants fill and return the provided instance, whatever its previous unit.
     */
    @Test
    void distance_whenResultIsProvided_returnsSameInstanceInMeters() {
        final var result = new Distance(1.0, DistanceUnit.MILE);
        final var expected = Geodesic.WGS84.inverse(LAT1, LON1, LAT2, LON2).getS12();

        assertSame(result, Geodesic.WGS84.distance(degrees(LAT1), degrees(LON1), degrees(LAT2), degrees(LON2),
                result));

        assertEquals(expected, result.getValue().doubleValue(), 0.0);
        assertEquals(DistanceUnit.METER, result.getUnit());
    }

    /**
     * Azimuth result variants fill and return the provided instance, whatever its previous unit.
     */
    @Test
    void initialAzimuth_whenResultIsProvided_returnsSameInstanceInRadians() {
        final var result = new Angle(1.0, AngleUnit.DEGREES);
        final var expected = Geodesic.WGS84.inverse(LAT1, LON1, LAT2, LON2);

        assertSame(result, Geodesic.WGS84.initialAzimuth(
                degrees(LAT1), degrees(LON1), degrees(LAT2), degrees(LON2), result));

        assertEquals(Math.toRadians(expected.getAzi1()), result.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, result.getUnit());
    }

    /**
     * Final azimuth result variants fill and return the provided instance.
     */
    @Test
    void finalAzimuth_whenResultIsProvided_returnsSameInstanceInRadians() {
        final var result = new Angle(1.0, AngleUnit.DEGREES);
        final var expected = Geodesic.WGS84.inverse(LAT1, LON1, LAT2, LON2);

        assertSame(result, Geodesic.WGS84.finalAzimuth(
                degrees(LAT1), degrees(LON1), degrees(LAT2), degrees(LON2), result));

        assertEquals(Math.toRadians(expected.getAzi2()), result.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, result.getUnit());
    }

    /**
     * Positions give the same values as the double methods, and their heights are ignored.
     */
    @Test
    void distance_whenPositionsHaveAnyHeight_ignoresHeight() {
        final var lat1 = Math.toRadians(LAT1);
        final var lon1 = Math.toRadians(LON1);
        final var lat2 = Math.toRadians(LAT2);
        final var lon2 = Math.toRadians(LON2);
        final var start = new NEDPosition(lat1, lon1, 1000.0);
        final var end = new NEDPosition(lat2, lon2, Double.NaN);
        final var geodesic = Geodesic.WGS84;

        final var distance = new Distance(0.0, DistanceUnit.FOOT);
        final var initial = new Angle(0.0, AngleUnit.DEGREES);
        final var last = new Angle(0.0, AngleUnit.DEGREES);
        assertSame(distance, geodesic.distance(start, end, distance));
        assertSame(initial, geodesic.initialAzimuth(start, end, initial));
        assertSame(last, geodesic.finalAzimuth(start, end, last));

        final var expectedDistance = geodesic.distance(lat1, lon1, lat2, lon2);
        final var expectedInitial = geodesic.initialAzimuth(lat1, lon1, lat2, lon2);
        final var expectedLast = geodesic.finalAzimuth(lat1, lon1, lat2, lon2);
        assertEquals(expectedDistance, distance.getValue().doubleValue(), 0.0);
        assertEquals(expectedDistance, geodesic.distance(start, end).getValue().doubleValue(), 0.0);
        assertEquals(expectedInitial, initial.getValue().doubleValue(), 0.0);
        assertEquals(expectedInitial, geodesic.initialAzimuth(start, end).getValue().doubleValue(), 0.0);
        assertEquals(expectedLast, last.getValue().doubleValue(), 0.0);
        assertEquals(expectedLast, geodesic.finalAzimuth(start, end).getValue().doubleValue(), 0.0);
    }

    /**
     * Inverse with positions returns the standard results of inverse in degrees.
     */
    @Test
    void inverse_whenPositions_returnsSameDataAsInverseInDegrees() {
        final var start = new NEDPosition(Math.toRadians(LAT1), Math.toRadians(LON1), 10.0);
        final var end = new NEDPosition(Math.toRadians(LAT2), Math.toRadians(LON2), 20.0);
        final var expected = Geodesic.WGS84.inverse(Math.toDegrees(start.getLatitude()),
                Math.toDegrees(start.getLongitude()), Math.toDegrees(end.getLatitude()),
                Math.toDegrees(end.getLongitude()));

        assertSameData(expected, Geodesic.WGS84.inverse(start, end));
    }

    /**
     * Destination in radians returns the results of direct in degrees, also for negative distances.
     */
    @Test
    void destination_whenRadians_returnsSameDataAsDirectInDegrees() {
        for (final var geodesic : geodesics()) {
            for (final var distance : new double[]{DISTANCE, -DISTANCE, 0.0}) {
                final var lat1 = Math.toRadians(LAT1);
                final var lon1 = Math.toRadians(LON1);
                final var azimuth = Math.toRadians(AZIMUTH);
                final var expected = geodesic.direct(
                        Math.toDegrees(lat1), Math.toDegrees(lon1), Math.toDegrees(azimuth), distance);

                assertSameData(expected, geodesic.destination(lat1, lon1, azimuth, distance));
                assertSameData(expected, geodesic.destination(
                        new NEDPosition(lat1, lon1, Double.POSITIVE_INFINITY), radians(azimuth),
                        new Distance(distance, DistanceUnit.METER)));
            }
        }
    }

    /**
     * Destination with angles in degrees and distances in other units matches direct.
     */
    @Test
    void destination_whenAnglesInDegreesAndDistanceInKilometers_returnsSameDataAsDirect() {
        final var kilometers = 831.0;
        final var expected = Geodesic.WGS84.direct(LAT1, LON1, AZIMUTH, 831000.0);

        final var result = Geodesic.WGS84.destination(degrees(LAT1), degrees(LON1), degrees(AZIMUTH),
                new Distance(kilometers, DistanceUnit.KILOMETER));

        assertSameData(expected, result);
    }

    /**
     * Latitudes at the poles are accepted.
     */
    @Test
    void distance_whenLatitudesAreAtThePoles_isAccepted() {
        final var expected = Geodesic.WGS84.inverse(90.0, 0.0, -90.0, 0.0).getS12();

        assertEquals(expected, Geodesic.WGS84.distance(HALF_PI, 0.0, -HALF_PI, 0.0), 0.0);
        assertEquals(expected, Geodesic.WGS84.distance(degrees(90.0), degrees(0.0), degrees(-90.0), degrees(0.0))
                .getValue().doubleValue(), 0.0);
        assertEquals(expected, Geodesic.WGS84.distance(
                radians(HALF_PI), radians(0.0), radians(-HALF_PI), radians(0.0)).getValue().doubleValue(), 0.0);
        assertEquals(expected, Geodesic.WGS84.distance(new NEDPosition(HALF_PI, 0.0, 0.0),
                new NEDPosition(-HALF_PI, 0.0, 0.0)).getValue().doubleValue(), DISTANCE_ERROR);
        assertEquals(90.0, Geodesic.WGS84.destination(HALF_PI, 0.0, 0.0, 0.0).getLat2(), ANGLE_ERROR);
    }

    /**
     * Invalid latitudes in radians are rejected by every double and position method.
     *
     * @param latitude invalid latitude (radians).
     */
    @ParameterizedTest
    @ValueSource(doubles = {1.5707963267948968, -1.5707963267948968, Double.NaN, Double.POSITIVE_INFINITY,
            Double.NEGATIVE_INFINITY})
    void distance_whenLatitudeInRadiansIsInvalid_throwsIllegalArgumentException(final double latitude) {
        final var geodesic = Geodesic.WGS84;
        final var valid = new NEDPosition(0.0, 0.0, 0.0);
        final var invalid = new NEDPosition(latitude, 0.0, 0.0);
        final var azimuth = radians(0.0);
        final var distance = new Distance(1.0, DistanceUnit.METER);

        assertAll(
                () -> assertRejected(() -> geodesic.distance(latitude, 0.0, 0.0, 0.0)),
                () -> assertRejected(() -> geodesic.distance(0.0, 0.0, latitude, 0.0)),
                () -> assertRejected(() -> geodesic.initialAzimuth(latitude, 0.0, 0.0, 0.0)),
                () -> assertRejected(() -> geodesic.finalAzimuth(0.0, 0.0, latitude, 0.0)),
                () -> assertRejected(() -> geodesic.destination(latitude, 0.0, 0.0, 1.0)),
                () -> assertRejected(() -> geodesic.distance(invalid, valid)),
                () -> assertRejected(() -> geodesic.initialAzimuth(valid, invalid)),
                () -> assertRejected(() -> geodesic.finalAzimuth(invalid, valid)),
                () -> assertRejected(() -> geodesic.inverse(valid, invalid)),
                () -> assertRejected(() -> geodesic.destination(invalid, azimuth, distance)));
    }

    /**
     * Invalid latitudes as angles are rejected.
     *
     * @param latitude invalid latitude (degrees).
     */
    @ParameterizedTest
    @ValueSource(doubles = {90.00000000000001, -90.00000000000001, Double.NaN, Double.POSITIVE_INFINITY})
    void distance_whenLatitudeAngleIsInvalid_throwsIllegalArgumentException(final double latitude) {
        final var geodesic = Geodesic.WGS84;
        final var zero = degrees(0.0);
        final var invalid = degrees(latitude);
        final var distance = new Distance(1.0, DistanceUnit.METER);

        assertAll(
                () -> assertRejected(() -> geodesic.distance(invalid, zero, zero, zero)),
                () -> assertRejected(() -> geodesic.distance(zero, zero, invalid, zero)),
                () -> assertRejected(() -> geodesic.initialAzimuth(invalid, zero, zero, zero)),
                () -> assertRejected(() -> geodesic.finalAzimuth(zero, zero, invalid, zero)),
                () -> assertRejected(() -> geodesic.destination(invalid, zero, zero, distance)));
    }

    /**
     * Non-finite longitudes, azimuths and distances are rejected.
     *
     * @param value non-finite value.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void destination_whenInputIsNotFinite_throwsIllegalArgumentException(final double value) {
        final var geodesic = Geodesic.WGS84;
        final var zero = degrees(0.0);
        final var invalid = degrees(value);
        final var valid = new NEDPosition(0.0, 0.0, 0.0);
        final var invalidPosition = new NEDPosition(0.0, value, 0.0);
        final var distance = new Distance(1.0, DistanceUnit.METER);
        final var invalidDistance = new Distance(value, DistanceUnit.METER);

        assertAll(
                () -> assertRejected(() -> geodesic.distance(0.0, value, 0.0, 0.0)),
                () -> assertRejected(() -> geodesic.distance(0.0, 0.0, 0.0, value)),
                () -> assertRejected(() -> geodesic.distance(zero, invalid, zero, zero)),
                () -> assertRejected(() -> geodesic.distance(zero, zero, zero, invalid)),
                () -> assertRejected(() -> geodesic.distance(invalidPosition, valid)),
                () -> assertRejected(() -> geodesic.distance(valid, invalidPosition)),
                () -> assertRejected(() -> geodesic.destination(0.0, value, 0.0, 1.0)),
                () -> assertRejected(() -> geodesic.destination(0.0, 0.0, value, 1.0)),
                () -> assertRejected(() -> geodesic.destination(0.0, 0.0, 0.0, value)),
                () -> assertRejected(() -> geodesic.destination(zero, invalid, zero, distance)),
                () -> assertRejected(() -> geodesic.destination(zero, zero, invalid, distance)),
                () -> assertRejected(() -> geodesic.destination(zero, zero, zero, invalidDistance)),
                () -> assertRejected(() -> geodesic.destination(invalidPosition, zero, distance)),
                () -> assertRejected(() -> geodesic.destination(valid, invalid, distance)),
                () -> assertRejected(() -> geodesic.destination(valid, zero, invalidDistance)));
    }

    /**
     * Asserts that a call is rejected.
     *
     * @param executable call to be executed.
     */
    private static void assertRejected(final Executable executable) {
        assertThrows(IllegalArgumentException.class, executable);
    }

    /**
     * Asserts that two results hold the same standard fields.
     *
     * @param expected expected data.
     * @param actual   actual data.
     */
    private static void assertSameData(final GeodesicData expected, final GeodesicData actual) {
        assertEquals(expected.getLat1(), actual.getLat1(), 0.0);
        assertEquals(expected.getLon1(), actual.getLon1(), 0.0);
        assertEquals(expected.getAzi1(), actual.getAzi1(), 0.0);
        assertEquals(expected.getLat2(), actual.getLat2(), 0.0);
        assertEquals(expected.getLon2(), actual.getLon2(), 0.0);
        assertEquals(expected.getAzi2(), actual.getAzi2(), 0.0);
        assertEquals(expected.getS12(), actual.getS12(), 0.0);
        assertEquals(expected.getA12(), actual.getA12(), 0.0);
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
     * Gets fixed and random pairs of points, each as latitude 1, longitude 1, latitude 2 and longitude 2 (degrees).
     *
     * @return pairs of points.
     */
    private static List<double[]> points() {
        final var points = new ArrayList<double[]>();
        points.add(new double[]{LAT1, LON1, LAT2, LON2});
        points.add(new double[]{LAT1, LON1, LAT1, LON1});
        points.add(new double[]{0.0, 0.0, 0.0, 180.0});

        final var random = new Random(SEED);
        for (var i = 0; i < RANDOM_POINTS; i++) {
            points.add(new double[]{
                    random.nextDouble(-90.0, 90.0), random.nextDouble(-180.0, 180.0),
                    random.nextDouble(-90.0, 90.0), random.nextDouble(-180.0, 180.0)});
        }
        return points;
    }

    /**
     * Creates an angle in degrees.
     *
     * @param value value (degrees).
     * @return an angle.
     */
    private static Angle degrees(final double value) {
        return new Angle(value, AngleUnit.DEGREES);
    }

    /**
     * Creates an angle in radians.
     *
     * @param value value (radians).
     * @return an angle.
     */
    private static Angle radians(final double value) {
        return new Angle(value, AngleUnit.RADIANS);
    }
}
