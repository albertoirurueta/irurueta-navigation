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
package com.irurueta.navigation.averaging;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.units.Angle;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.DistanceUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for the distances over the geodesic of {@link PositionWithCovariance}.
 */
class PositionWithCovarianceDistanceTest {

    /**
     * Latitude of the tested position (degrees).
     */
    private static final double LATITUDE = 41.0;

    /**
     * Longitude of the tested position (degrees).
     */
    private static final double LONGITUDE = 2.0;

    /**
     * Height of the tested position (m).
     */
    private static final double HEIGHT = 100.0;

    /**
     * Confidence used by default.
     */
    private static final double CONFIDENCE = 0.95;

    /**
     * Factor of a 95% confidence for 1 dimension.
     */
    private static final double FACTOR_1D = 1.9600;

    /**
     * Factor of a 95% confidence for 2 dimensions.
     */
    private static final double FACTOR_2D = 2.4477;

    /**
     * Tolerance of values computed with factors having four decimals.
     */
    private static final double FACTOR_TOLERANCE = 5e-2;

    /**
     * Tolerance for lengths (m).
     */
    private static final double TOLERANCE = 1e-6;

    /**
     * Relative tolerance for areas.
     */
    private static final double AREA_TOLERANCE = 1e-3;

    /**
     * Standard deviation along north (m).
     */
    private static final double NORTH_DEVIATION = 300.0;

    /**
     * Standard deviation along east (m).
     */
    private static final double EAST_DEVIATION = 200.0;

    /**
     * Covariance between north and east (m^2).
     */
    private static final double CORRELATION = 30000.0;

    /**
     * Standard deviation along down (m).
     */
    private static final double DOWN_DEVIATION = 1.0;

    /**
     * Number of positions of a boundary.
     */
    private static final int POSITIONS = 360;

    /**
     * An isotropic covariance has the same radius for every azimuth.
     *
     * @param azimuth azimuth in degrees.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-135.0, 0.0, 33.0, 90.0, 180.0, 400.0})
    void getRadius_whenIsotropic_returnsFactorTimesDeviation(final double azimuth) throws AlgebraException {
        final var value = value(NORTH_DEVIATION, NORTH_DEVIATION, 0.0);

        assertEquals(FACTOR_2D * NORTH_DEVIATION, value.getRadius(Math.toRadians(azimuth), CONFIDENCE),
                FACTOR_TOLERANCE);
    }

    /**
     * The largest and smallest radii are the horizontal accuracies, at the azimuths of the axes.
     *
     * @param correlation covariance between north and east.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-CORRELATION, 0.0, CORRELATION})
    void getRadius_whenAnisotropic_extremesEqualHorizontalAccuracy(final double correlation)
            throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, correlation);
        final var accuracy = value.getHorizontalAccuracy(CONFIDENCE);
        final var largest = accuracy.getLargestAccuracyMeters();
        final var smallest = accuracy.getSmallestAccuracyMeters();
        final var azimuth = value.getMajorAxisAzimuth();

        assertEquals(largest, value.getRadius(azimuth, CONFIDENCE), TOLERANCE);
        assertEquals(largest, value.getRadius(azimuth + Math.PI, CONFIDENCE), TOLERANCE);
        assertEquals(smallest, value.getRadius(azimuth + Math.PI / 2.0, CONFIDENCE), TOLERANCE);
        for (var i = 0; i < POSITIONS; i++) {
            final var radius = value.getRadius(Math.toRadians(i), CONFIDENCE);
            assertTrue(radius <= largest + TOLERANCE);
            assertTrue(radius >= smallest - TOLERANCE);
        }
    }

    /**
     * The radius given an angle is the radius given radians, as a distance.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getRadius_whenAngle_returnsDistance() throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, CORRELATION);

        final var radius = value.getRadius(new Angle(LATITUDE, AngleUnit.DEGREES), CONFIDENCE);

        assertEquals(DistanceUnit.METER, radius.getUnit());
        assertEquals(value.getRadius(Math.toRadians(LATITUDE), CONFIDENCE), radius.getValue().doubleValue(),
                TOLERANCE);
    }

    /**
     * A rank 1 covariance only has a radius along its axis.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getRadius_whenRankOne_returnsZeroOutOfAxis() throws AlgebraException {
        final var value = value(NORTH_DEVIATION, NORTH_DEVIATION, NORTH_DEVIATION * NORTH_DEVIATION);

        // variance along the diagonal is twice the variance of each coordinate
        assertEquals(FACTOR_2D * NORTH_DEVIATION * Math.sqrt(2.0), value.getRadius(Math.PI / 4.0, CONFIDENCE),
                FACTOR_TOLERANCE);
        assertEquals(0.0, value.getRadius(0.0, CONFIDENCE));
        assertEquals(0.0, value.getRadius(-Math.PI / 4.0, CONFIDENCE));
    }

    /**
     * A zero covariance has no radius nor interval.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getRadius_whenZeroCovariance_returnsZero() throws AlgebraException {
        final var value = value(0.0, 0.0, 0.0);

        assertEquals(0.0, value.getRadius(1.0, CONFIDENCE));
        assertEquals(0.0, value.getAzimuthInterval(1.0, CONFIDENCE));
    }

    /**
     * The interval uses the variance along the azimuth and the factor of one dimension.
     *
     * @param azimuth  azimuth in degrees.
     * @param variance variance along the azimuth.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"0,90000", "90,40000", "180,90000", "45,95000", "-45,35000"})
    void getAzimuthInterval_whenCorrelated_returnsFactorTimesDeviationAlongAzimuth(
            final double azimuth, final double variance) throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, CORRELATION);

        assertEquals(FACTOR_1D * Math.sqrt(variance),
                value.getAzimuthInterval(Math.toRadians(azimuth), CONFIDENCE), FACTOR_TOLERANCE);
    }

    /**
     * The interval given an angle is the interval given radians, as a distance.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getAzimuthInterval_whenAngle_returnsDistance() throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, CORRELATION);

        final var interval = value.getAzimuthInterval(new Angle(LATITUDE, AngleUnit.DEGREES), CONFIDENCE);

        assertEquals(DistanceUnit.METER, interval.getUnit());
        assertEquals(value.getAzimuthInterval(Math.toRadians(LATITUDE), CONFIDENCE),
                interval.getValue().doubleValue(), TOLERANCE);
    }

    /**
     * Invalid azimuths are rejected.
     *
     * @param azimuth invalid azimuth.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void getRadius_whenAzimuthNotFinite_throwsIllegalArgumentException(final double azimuth)
            throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, 0.0);
        final var angle = new Angle(azimuth, AngleUnit.RADIANS);

        assertThrows(IllegalArgumentException.class, () -> value.getRadius(azimuth, CONFIDENCE));
        assertThrows(IllegalArgumentException.class, () -> value.getRadius(angle, CONFIDENCE));
        assertThrows(IllegalArgumentException.class, () -> value.getAzimuthInterval(azimuth, CONFIDENCE));
        assertThrows(IllegalArgumentException.class, () -> value.getAzimuthInterval(angle, CONFIDENCE));
    }

    /**
     * A null azimuth is rejected.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getRadius_whenAzimuthNull_throwsIllegalArgumentException() throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, 0.0);

        assertThrows(IllegalArgumentException.class, () -> value.getRadius((Angle) null, CONFIDENCE));
        assertThrows(IllegalArgumentException.class, () -> value.getAzimuthInterval((Angle) null, CONFIDENCE));
    }

    /**
     * Invalid confidences are rejected.
     *
     * @param confidence invalid confidence.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-0.5, 0.0, 1.0, 1.5, Double.NaN})
    void getRadius_whenInvalidConfidence_throwsIllegalArgumentException(final double confidence)
            throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, 0.0);

        assertThrows(IllegalArgumentException.class, () -> value.getRadius(0.0, confidence));
        assertThrows(IllegalArgumentException.class, () -> value.getAzimuthInterval(0.0, confidence));
        assertThrows(IllegalArgumentException.class, () -> value.getBoundary(confidence, POSITIONS));
    }

    /**
     * Fewer than 3 positions are rejected.
     *
     * @param numberOfPositions invalid number of positions.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(ints = {-1, 0, 2})
    void getBoundary_whenTooFewPositions_throwsIllegalArgumentException(final int numberOfPositions)
            throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, 0.0);

        assertThrows(IllegalArgumentException.class, () -> value.getBoundary(CONFIDENCE, numberOfPositions));
    }

    /**
     * The boundary starts at the major axis and goes counter-clockwise without repeating the first position.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getBoundary_whenFourPositions_startsAtMajorAxisCounterClockwise() throws AlgebraException {
        final var value = value(NORTH_DEVIATION, EAST_DEVIATION, 0.0);

        final var boundary = value.getBoundary(CONFIDENCE, 4);

        assertEquals(4, boundary.size());
        final var mean = value.getNedPosition();
        // north, west, south and east
        assertTrue(boundary.get(0).getLatitude() > mean.getLatitude());
        assertTrue(boundary.get(1).getLongitude() < mean.getLongitude());
        assertTrue(boundary.get(2).getLatitude() < mean.getLatitude());
        assertTrue(boundary.get(3).getLongitude() > mean.getLongitude());
        assertNotEquals(boundary.getFirst(), boundary.getLast());
        assertTrue(boundary.stream().allMatch(position -> position.getHeight() == HEIGHT));
    }

    /**
     * Positions of the boundary lie at the radius of their azimuth, and its area is that of the ellipse, also across
     * the 180 degrees meridian, around a pole and at a pole.
     *
     * @param latitude    latitude in degrees.
     * @param longitude   longitude in degrees.
     * @param correlation covariance between north and east.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"41,2,0", "41,2,30000", "41,2,-30000", "0,180,30000", "41,179.999,30000", "-41,-179.999,-30000",
            "89.9999,10,30000", "-89.9999,10,30000", "90,10,30000", "-90,0,0"})
    void getBoundary_whenFullRank_positionsLieAtRadiusAndAreaIsThatOfEllipse(
            final double latitude, final double longitude, final double correlation) throws AlgebraException {
        final var value = value(latitude, longitude, NORTH_DEVIATION, EAST_DEVIATION, correlation);

        final var boundary = value.getBoundary(CONFIDENCE, POSITIONS);

        assertEquals(POSITIONS, boundary.size());
        assertAtRadius(value, boundary);
        final var area = Math.PI * value.getHorizontalSemiMajorAxis(CONFIDENCE)
                * value.getHorizontalSemiMinorAxis(CONFIDENCE);
        assertEquals(area, Geodesic.WGS84.area(boundary), AREA_TOLERANCE * area);
    }

    /**
     * A region across the 180 degrees meridian has positions at both sides of it.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getBoundary_whenAcrossAntimeridian_hasLongitudesOfBothSigns() throws AlgebraException {
        final var value = value(LATITUDE, 180.0, NORTH_DEVIATION, EAST_DEVIATION, 0.0);

        final var boundary = value.getBoundary(CONFIDENCE, POSITIONS);

        assertTrue(boundary.stream().anyMatch(position -> position.getLongitude() > 0.0));
        assertTrue(boundary.stream().anyMatch(position -> position.getLongitude() < 0.0));
    }

    /**
     * A rank 1 covariance gives the segment of its axis.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getBoundary_whenRankOne_returnsSegment() throws AlgebraException {
        final var value = value(NORTH_DEVIATION, NORTH_DEVIATION, NORTH_DEVIATION * NORTH_DEVIATION);
        final var mean = value.getNedPosition();
        final var semiMajorAxis = value.getHorizontalSemiMajorAxis(CONFIDENCE);

        final var boundary = value.getBoundary(CONFIDENCE, POSITIONS);

        for (var i = 0; i < POSITIONS; i++) {
            final var expected = semiMajorAxis * Math.abs(Math.cos(2.0 * Math.PI * i / POSITIONS));
            assertEquals(expected,
                    Geodesic.WGS84.inverse(mean, boundary.get(i)).getDistanceMeters(), TOLERANCE);
        }
    }

    /**
     * A zero covariance gives the mean.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getBoundary_whenZeroCovariance_returnsMean() throws AlgebraException {
        final var value = value(0.0, 0.0, 0.0);
        final var mean = value.getNedPosition();

        final var boundary = value.getBoundary(CONFIDENCE, POSITIONS);

        for (final var position : boundary) {
            assertEquals(0.0, Geodesic.WGS84.inverse(mean, position).getDistanceMeters(), TOLERANCE);
        }
    }

    /**
     * Checks that each position is at the radius of its azimuth from the mean.
     *
     * @param value    value having the mean and the covariance.
     * @param boundary positions to be checked.
     */
    private static void assertAtRadius(final PositionWithCovariance value, final List<NEDPosition> boundary) {
        final var mean = value.getNedPosition();
        for (final var position : boundary) {
            final var data = Geodesic.WGS84.inverse(mean, position);
            assertEquals(value.getRadius(data.getInitialAzimuth(), CONFIDENCE), data.getDistanceMeters(),
                    TOLERANCE);
        }
    }

    /**
     * Creates a value at the default position.
     *
     * @param northDeviation standard deviation along north.
     * @param eastDeviation  standard deviation along east.
     * @param correlation    covariance between north and east.
     * @return the value.
     * @throws AlgebraException if the matrix cannot be built.
     */
    private static PositionWithCovariance value(
            final double northDeviation, final double eastDeviation, final double correlation)
            throws AlgebraException {
        return value(LATITUDE, LONGITUDE, northDeviation, eastDeviation, correlation);
    }

    /**
     * Creates a value.
     *
     * @param latitude       latitude in degrees.
     * @param longitude      longitude in degrees.
     * @param northDeviation standard deviation along north.
     * @param eastDeviation  standard deviation along east.
     * @param correlation    covariance between north and east.
     * @return the value.
     * @throws AlgebraException if the matrix cannot be built.
     */
    private static PositionWithCovariance value(
            final double latitude, final double longitude, final double northDeviation,
            final double eastDeviation, final double correlation) throws AlgebraException {
        final var covariance = Matrix.diagonal(new double[]{northDeviation * northDeviation,
                eastDeviation * eastDeviation, DOWN_DEVIATION * DOWN_DEVIATION});
        covariance.setElementAt(0, 1, correlation);
        covariance.setElementAt(1, 0, correlation);
        return new PositionWithCovariance(
                new NEDPosition(Math.toRadians(latitude), Math.toRadians(longitude), HEIGHT), covariance);
    }
}
