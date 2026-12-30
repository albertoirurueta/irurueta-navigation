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
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.FrameType;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.DistanceUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PositionWithCovariance}.
 */
class PositionWithCovarianceTest {

    /**
     * Latitude of the tested position (rad).
     */
    private static final double LATITUDE = Math.toRadians(41.0);

    /**
     * Longitude of the tested position (rad).
     */
    private static final double LONGITUDE = Math.toRadians(2.0);

    /**
     * Height of the tested position (m).
     */
    private static final double HEIGHT = 100.0;

    /**
     * Confidence used by default.
     */
    private static final double CONFIDENCE = 0.95;

    /**
     * Tolerance for lengths and covariances.
     */
    private static final double TOLERANCE = 1e-8;

    /**
     * Tolerance for angles (rad).
     */
    private static final double ANGLE_TOLERANCE = 1e-7;

    /**
     * Tolerance for positions (m).
     */
    private static final double POSITION_TOLERANCE = 1e-6;

    /**
     * Tolerance of the factors, which are given with three decimals.
     */
    private static final double FACTOR_TOLERANCE = 1e-3;

    /**
     * Standard deviation along north (m).
     */
    private static final double NORTH_DEVIATION = 3.0;

    /**
     * Standard deviation along east (m).
     */
    private static final double EAST_DEVIATION = 2.0;

    /**
     * Standard deviation along down (m).
     */
    private static final double DOWN_DEVIATION = 1.0;

    /**
     * A ground position and a diagonal covariance are kept, with NED axes and the WGS84 geodesic.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void constructor_whenNedPosition_keepsPositionCovarianceAndDefaults() throws AlgebraException {
        final var position = position();
        final var value = new PositionWithCovariance(position, diagonal());

        assertEquals(FrameType.LOCAL_NAVIGATION_FRAME, value.getFrameType());
        assertSame(Geodesic.WGS84, value.getGeodesic());
        assertEquals(position, value.getNedPosition());
        assertTrue(diagonal().equals(value.getCovariance(), 0.0));
        assertTrue(diagonal().equals(value.getNedCovariance(), 0.0));
    }

    /**
     * Converting to ECEF and building a value from the ECEF results gives back the NED position and covariance.
     *
     * @param latitude  latitude in degrees.
     * @param longitude longitude in degrees.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"41.0, 2.0", "41.0, 180.0", "-41.0, -179.9999", "90.0, 30.0", "-90.0, 0.0"})
    void constructor_whenEcefPosition_returnsOriginalNedValues(final double latitude, final double longitude)
            throws AlgebraException {
        final var original = new PositionWithCovariance(
                new NEDPosition(Math.toRadians(latitude), Math.toRadians(longitude), HEIGHT), correlated());

        final var value = new PositionWithCovariance(original.getEcefPosition(), original.getEcefCovariance(),
                Geodesic.WGS84);

        assertEquals(FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME, value.getFrameType());
        assertTrue(original.getEcefCovariance().equals(value.getCovariance(), 0.0));
        final var back = new PositionWithCovariance(value.getNedPosition(), value.getNedCovariance());
        assertTrue(original.getEcefPosition().equals(back.getEcefPosition(), POSITION_TOLERANCE));
        assertTrue(original.getEcefCovariance().equals(back.getEcefCovariance(), TOLERANCE));
        assertArrayEquals(original.getSemiAxesLengths(CONFIDENCE), value.getSemiAxesLengths(CONFIDENCE), TOLERANCE);
    }

    /**
     * An ECEF position without an explicit geodesic uses WGS84.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void constructor_whenEcefPositionWithoutGeodesic_usesWgs84() throws AlgebraException {
        final var ecef = new PositionWithCovariance(position(), diagonal()).getEcefPosition();

        final var value = new PositionWithCovariance(ecef, diagonal());

        assertSame(Geodesic.WGS84, value.getGeodesic());
        assertEquals(ecef, value.getEcefPosition());
    }

    /**
     * Arguments and returned objects are copied.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void constructor_whenArgumentsAndResultsAreModified_keepsValues() throws AlgebraException {
        final var position = position();
        final var covariance = diagonal();
        final var value = new PositionWithCovariance(position, covariance);
        final var ecefPosition = value.getEcefPosition();
        final var ecef = new PositionWithCovariance(ecefPosition, covariance);

        position.setHeight(0.0);
        ecefPosition.setX(0.0);
        covariance.setElementAt(0, 0, 0.0);
        value.getNedPosition().setHeight(0.0);
        value.getEcefPosition().setX(0.0);
        value.getCovariance().setElementAt(0, 0, 0.0);
        value.getNedCovariance().setElementAt(0, 0, 0.0);
        value.getEcefCovariance().setElementAt(0, 0, 0.0);
        value.getNedSemiAxesDirections().setElementAt(0, 0, 0.0);

        assertEquals(position(), value.getNedPosition());
        assertTrue(diagonal().equals(value.getNedCovariance(), 0.0));
        assertTrue(diagonal().equals(ecef.getEcefCovariance(), 0.0));
        assertEquals(value.getEcefPosition(), ecef.getEcefPosition());
        assertEquals(NORTH_DEVIATION, value.getNorthStandardDeviation(), TOLERANCE);
        assertEquals(1.0, Math.abs(value.getNedSemiAxesDirections().getElementAt(0, 0)), TOLERANCE);
    }

    /**
     * A covariance with a negligible asymmetry is made exactly symmetric.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void constructor_whenNegligiblyAsymmetric_symmetrizes() throws AlgebraException {
        final var covariance = correlated();
        covariance.setElementAt(0, 1, Math.nextUp(covariance.getElementAt(0, 1)));

        final var result = new PositionWithCovariance(position(), covariance).getCovariance();

        assertEquals(result.getElementAt(0, 1), result.getElementAt(1, 0), 0.0);
    }

    /**
     * Null arguments are rejected.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void constructor_whenNullArguments_throwsIllegalArgumentException() throws AlgebraException {
        final var position = position();
        final var ecef = new ECEFPosition();
        final var covariance = diagonal();

        assertThrows(IllegalArgumentException.class,
                () -> new PositionWithCovariance((NEDPosition) null, covariance));
        assertThrows(IllegalArgumentException.class,
                () -> new PositionWithCovariance((ECEFPosition) null, covariance));
        assertThrows(IllegalArgumentException.class, () -> new PositionWithCovariance(position, null));
        assertThrows(IllegalArgumentException.class, () -> new PositionWithCovariance(ecef, null));
        assertThrows(IllegalArgumentException.class,
                () -> new PositionWithCovariance(position, covariance, null));
        assertThrows(IllegalArgumentException.class, () -> new PositionWithCovariance(ecef, covariance, null));
    }

    /**
     * Invalid NED coordinates are rejected.
     *
     * @param latitude  latitude in radians.
     * @param longitude longitude in radians.
     * @param height    height in meters.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"NaN, 0.0, 0.0", "0.0, Infinity, 0.0", "0.0, 0.0, NaN", "1.6, 0.0, 0.0", "-1.6, 0.0, 0.0",
            "0.0, 0.0, -6370000.0", "0.5, 0.5, 1e160", "0.5, 0.5, 1e200"})
    void constructor_whenInvalidNedPosition_throwsIllegalArgumentException(
            final double latitude, final double longitude, final double height) throws AlgebraException {
        final var position = new NEDPosition(latitude, longitude, height);
        final var covariance = diagonal();

        assertThrows(IllegalArgumentException.class, () -> new PositionWithCovariance(position, covariance));
    }

    /**
     * Invalid ECEF coordinates are rejected.
     *
     * @param x x coordinate in meters.
     * @param y y coordinate in meters.
     * @param z z coordinate in meters.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"NaN, 0.0, 7000000.0", "7000000.0, Infinity, 0.0", "0.0, 7000000.0, NaN", "1000.0, 0.0, 0.0",
            "1e160, 0.0, 0.0", "1e200, 1.0, 1.0"})
    void constructor_whenInvalidEcefPosition_throwsIllegalArgumentException(
            final double x, final double y, final double z) throws AlgebraException {
        final var position = new ECEFPosition(x, y, z);
        final var covariance = diagonal();

        assertThrows(IllegalArgumentException.class, () -> new PositionWithCovariance(position, covariance));
    }

    /**
     * Covariances of the wrong size, not finite, asymmetric or indefinite are rejected.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void constructor_whenInvalidCovariance_throwsIllegalArgumentException() throws AlgebraException {
        final var position = position();
        final var ecef = new PositionWithCovariance(position, diagonal()).getEcefPosition();
        final var asymmetric = diagonal();
        asymmetric.setElementAt(0, 1, 1.0);
        final var notFinite = diagonal();
        notFinite.setElementAt(2, 2, Double.NaN);
        final var indefinite = diagonal();
        indefinite.setElementAt(1, 1, -1.0);

        for (final var covariance : new Matrix[]{
                Matrix.identity(2, 2), new Matrix(3, 2), asymmetric, notFinite, indefinite}) {
            assertThrows(IllegalArgumentException.class, () -> new PositionWithCovariance(position, covariance));
            assertThrows(IllegalArgumentException.class, () -> new PositionWithCovariance(ecef, covariance));
        }
    }

    /**
     * Changing the frame keeps everything else, and asking for the same frame returns the same instance.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void toEcef_whenNedAxes_keepsValuesWithEcefAxes() throws AlgebraException {
        final var geodesic = new Geodesic(Geodesic.WGS84.getMajorRadius(), Geodesic.WGS84.getFlattening());
        final var value = new PositionWithCovariance(position(), correlated(), geodesic);

        final var ecef = value.toEcef();

        assertNotSame(value, ecef);
        assertSame(ecef, ecef.toEcef());
        assertSame(value, value.toNed());
        assertEquals(FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME, ecef.getFrameType());
        assertSame(geodesic, ecef.getGeodesic());
        assertEquals(value.getNedPosition(), ecef.getNedPosition());
        assertEquals(value.getEcefPosition(), ecef.getEcefPosition());
        assertTrue(value.getEcefCovariance().equals(ecef.getCovariance(), 0.0));
        assertTrue(value.getNedCovariance().equals(ecef.getNedCovariance(), 0.0));

        final var ned = ecef.toNed();

        assertEquals(FrameType.LOCAL_NAVIGATION_FRAME, ned.getFrameType());
        assertTrue(value.getCovariance().equals(ned.getCovariance(), 0.0));
    }

    /**
     * The semi-axes of a diagonal covariance are its standard deviations along north, east and down.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getSemiAxesLengths_whenDiagonalCovariance_returnsScaledStandardDeviations() throws AlgebraException {
        final var value = new PositionWithCovariance(position(), diagonal());
        final var factor = PrincipalAxes.factor(CONFIDENCE, 3);

        assertArrayEquals(new double[]{factor * NORTH_DEVIATION, factor * EAST_DEVIATION, factor * DOWN_DEVIATION},
                value.getSemiAxesLengths(CONFIDENCE), TOLERANCE);
        final var directions = value.getNedSemiAxesDirections();
        for (var i = 0; i < 3; i++) {
            assertEquals(1.0, Math.abs(directions.getElementAt(i, i)), TOLERANCE);
        }
        final var distances = value.getSemiAxesLengthsAsDistances(CONFIDENCE);
        assertEquals(factor * NORTH_DEVIATION, distances[0].getValue().doubleValue(), TOLERANCE);
        assertEquals(DistanceUnit.METER, distances[0].getUnit());
    }

    /**
     * The semi-axes lengths agree with the existing 3D accuracy.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getAccuracy3D_whenConfidence_agreesWithSemiAxesLengths() throws AlgebraException {
        final var value = new PositionWithCovariance(position(), correlated());

        final var accuracy = value.getAccuracy3D(CONFIDENCE);
        final var lengths = value.getSemiAxesLengths(CONFIDENCE);

        assertEquals(CONFIDENCE, accuracy.getConfidence(), TOLERANCE);
        assertEquals(accuracy.getLargestAccuracyMeters(), lengths[0], TOLERANCE);
        assertEquals(accuracy.getSmallestAccuracyMeters(), lengths[2], TOLERANCE);
        assertTrue(value.getNedCovariance().equals(accuracy.getCovarianceMatrix(), 0.0));
    }

    /**
     * The horizontal semi-axes agree with the existing 2D accuracy.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getHorizontalAccuracy_whenConfidence_agreesWithHorizontalSemiAxes() throws AlgebraException {
        final var value = new PositionWithCovariance(position(), correlated());

        final var accuracy = value.getHorizontalAccuracy(CONFIDENCE);

        assertEquals(CONFIDENCE, accuracy.getConfidence(), TOLERANCE);
        assertEquals(accuracy.getLargestAccuracyMeters(), value.getHorizontalSemiMajorAxis(CONFIDENCE), TOLERANCE);
        assertEquals(accuracy.getSmallestAccuracyMeters(), value.getHorizontalSemiMinorAxis(CONFIDENCE), TOLERANCE);
        assertEquals(value.getHorizontalSemiMajorAxis(CONFIDENCE),
                value.getHorizontalSemiMajorAxisAsDistance(CONFIDENCE).getValue().doubleValue(), TOLERANCE);
        assertEquals(value.getHorizontalSemiMinorAxis(CONFIDENCE),
                value.getHorizontalSemiMinorAxisAsDistance(CONFIDENCE).getValue().doubleValue(), TOLERANCE);
    }

    /**
     * Confidences outside (0, 1) are rejected by every method taking one.
     *
     * @param confidence invalid confidence.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, 1.0, -0.5, 1.5, Double.NaN})
    void getSemiAxesLengths_whenInvalidConfidence_throwsIllegalArgumentException(final double confidence)
            throws AlgebraException {
        final var value = new PositionWithCovariance(position(), diagonal());

        assertThrows(IllegalArgumentException.class, () -> value.getSemiAxesLengths(confidence));
        assertThrows(IllegalArgumentException.class, () -> value.getSemiAxesLengthsAsDistances(confidence));
        assertThrows(IllegalArgumentException.class, () -> value.getAccuracy3D(confidence));
        assertThrows(IllegalArgumentException.class, () -> value.getHorizontalAccuracy(confidence));
        assertThrows(IllegalArgumentException.class, () -> value.getHorizontalSemiMajorAxis(confidence));
        assertThrows(IllegalArgumentException.class, () -> value.getHorizontalSemiMinorAxis(confidence));
    }

    /**
     * Factors in 2D and 3D match those of the chi-square distribution.
     *
     * @param confidence       confidence.
     * @param horizontalFactor expected 2D factor.
     * @param factor           expected 3D factor.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"0.6827, 1.515, 1.878", "0.95, 2.448, 2.795", "0.99, 3.035, 3.368"})
    void getSemiAxesLengths_whenUnitCovariance_returnsExpectedFactors(
            final double confidence, final double horizontalFactor, final double factor) throws AlgebraException {
        final var value = new PositionWithCovariance(position(), Matrix.identity(3, 3));

        assertEquals(factor, value.getSemiAxesLengths(confidence)[0], FACTOR_TOLERANCE);
        assertEquals(horizontalFactor, value.getHorizontalSemiMajorAxis(confidence), FACTOR_TOLERANCE);
    }

    /**
     * Each direction is an eigenvector of the covariance of its frame, and both frames are related by the rotation.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getEcefSemiAxesDirections_whenCorrelatedCovariance_returnsRotatedEigenvectors() throws AlgebraException {
        final var value = new PositionWithCovariance(position(), correlated());
        final var factor = PrincipalAxes.factor(CONFIDENCE, 3);
        final var lengths = value.getSemiAxesLengths(CONFIDENCE);

        final var ned = value.getNedSemiAxesDirections();
        final var ecef = value.getEcefSemiAxesDirections();

        final var rotation = CoordinateTransformation.nedToEcefMatrix(LATITUDE, LONGITUDE);
        assertTrue(rotation.multiplyAndReturnNew(ned).equals(ecef, TOLERANCE));
        final var nedProduct = value.getNedCovariance().multiplyAndReturnNew(ned);
        final var ecefProduct = value.getEcefCovariance().multiplyAndReturnNew(ecef);
        for (var j = 0; j < 3; j++) {
            final var variance = Math.pow(lengths[j] / factor, 2.0);
            for (var i = 0; i < 3; i++) {
                assertEquals(variance * ned.getElementAt(i, j), nedProduct.getElementAt(i, j), TOLERANCE);
                assertEquals(variance * ecef.getElementAt(i, j), ecefProduct.getElementAt(i, j), TOLERANCE);
            }
        }
    }

    /**
     * The azimuth of the major axis follows the correlation between north and east.
     *
     * @param northVariance   variance along north.
     * @param eastVariance    variance along east.
     * @param covarianceValue covariance between north and east.
     * @param expected        expected azimuth in degrees.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"4.0, 4.0, 2.0, 45.0", "4.0, 4.0, -2.0, 135.0", "9.0, 4.0, 0.0, 0.0", "4.0, 9.0, 0.0, 90.0"})
    void getMajorAxisAzimuth_whenHorizontalCovariance_returnsAzimuthFromNorth(
            final double northVariance, final double eastVariance, final double covarianceValue,
            final double expected) throws AlgebraException {
        final var covariance = Matrix.diagonal(new double[]{northVariance, eastVariance, 1.0});
        covariance.setElementAt(0, 1, covarianceValue);
        covariance.setElementAt(1, 0, covarianceValue);
        final var value = new PositionWithCovariance(position(), covariance);

        final var azimuth = value.getMajorAxisAzimuth();

        assertTrue(azimuth >= 0.0 && azimuth < Math.PI);
        // axes are directionless, so the difference is taken modulo pi
        assertEquals(0.0, Math.IEEEremainder(azimuth - Math.toRadians(expected), Math.PI), ANGLE_TOLERANCE);
        final var angle = value.getMajorAxisAzimuthAngle();
        assertEquals(azimuth, angle.getValue().doubleValue(), 0.0);
        assertEquals(AngleUnit.RADIANS, angle.getUnit());
    }

    /**
     * Named standard deviations are the square roots of the diagonals in both frames.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getNorthStandardDeviation_whenDiagonalCovariance_returnsSquareRootsOfDiagonals() throws AlgebraException {
        final var value = new PositionWithCovariance(position(), diagonal());
        final var ecef = value.getEcefCovariance();

        assertArrayEquals(new double[]{NORTH_DEVIATION, EAST_DEVIATION, DOWN_DEVIATION,
                Math.sqrt(ecef.getElementAt(0, 0)), Math.sqrt(ecef.getElementAt(1, 1)),
                Math.sqrt(ecef.getElementAt(2, 2))},
                new double[]{value.getNorthStandardDeviation(), value.getEastStandardDeviation(),
                        value.getDownStandardDeviation(), value.getXStandardDeviation(),
                        value.getYStandardDeviation(), value.getZStandardDeviation()}, TOLERANCE);
        assertArrayEquals(new double[]{value.getNorthStandardDeviation(), value.getEastStandardDeviation(),
                value.getDownStandardDeviation(), value.getXStandardDeviation(), value.getYStandardDeviation(),
                value.getZStandardDeviation()},
                new double[]{value.getNorthStandardDeviationAsDistance().getValue().doubleValue(),
                        value.getEastStandardDeviationAsDistance().getValue().doubleValue(),
                        value.getDownStandardDeviationAsDistance().getValue().doubleValue(),
                        value.getXStandardDeviationAsDistance().getValue().doubleValue(),
                        value.getYStandardDeviationAsDistance().getValue().doubleValue(),
                        value.getZStandardDeviationAsDistance().getValue().doubleValue()}, 0.0);
    }

    /**
     * A singular covariance, also when rotated, gives a semi-axis of zero length and no NaN value.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getSemiAxesLengths_whenSingularCovariance_returnsZeroSemiAxis() throws AlgebraException {
        final var covariance = Matrix.diagonal(new double[]{NORTH_DEVIATION * NORTH_DEVIATION, 0.0, 0.0});
        final var original = new PositionWithCovariance(position(), covariance);

        final var value = new PositionWithCovariance(original.getEcefPosition(), original.getEcefCovariance());

        final var lengths = value.getSemiAxesLengths(CONFIDENCE);
        assertEquals(0.0, lengths[1], POSITION_TOLERANCE);
        assertEquals(0.0, lengths[2], POSITION_TOLERANCE);
        assertEquals(0.0, value.getHorizontalSemiMinorAxis(CONFIDENCE), POSITION_TOLERANCE);
        assertEquals(0.0, value.getEastStandardDeviation(), POSITION_TOLERANCE);
        assertEquals(0.0, value.getDownStandardDeviation(), POSITION_TOLERANCE);
        assertEquals(0.0, original.getEastStandardDeviation(), 0.0);
        assertEquals(0.0, value.getAccuracy3D(CONFIDENCE).getSmallestAccuracyMeters(), POSITION_TOLERANCE);
    }

    /**
     * A zero covariance gives zero lengths and standard deviations.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void getSemiAxesLengths_whenZeroCovariance_returnsZeros() throws AlgebraException {
        final var value = new PositionWithCovariance(position(), new Matrix(3, 3));

        assertArrayEquals(new double[3], value.getSemiAxesLengths(CONFIDENCE), 0.0);
        assertEquals(0.0, value.getHorizontalSemiMajorAxis(CONFIDENCE), 0.0);
        assertEquals(0.0, value.getXStandardDeviation(), 0.0);
        assertTrue(Double.isFinite(value.getMajorAxisAzimuth()));
    }

    /**
     * Creates the tested position.
     *
     * @return a new position.
     */
    private static NEDPosition position() {
        return new NEDPosition(LATITUDE, LONGITUDE, HEIGHT);
    }

    /**
     * Creates a diagonal NED covariance.
     *
     * @return a new matrix.
     * @throws AlgebraException if the matrix cannot be built.
     */
    private static Matrix diagonal() throws AlgebraException {
        return Matrix.diagonal(new double[]{NORTH_DEVIATION * NORTH_DEVIATION, EAST_DEVIATION * EAST_DEVIATION,
                DOWN_DEVIATION * DOWN_DEVIATION});
    }

    /**
     * Creates a positive definite NED covariance with correlated errors.
     *
     * @return a new matrix.
     * @throws AlgebraException if the matrix cannot be built.
     */
    private static Matrix correlated() throws AlgebraException {
        final var result = diagonal();
        result.setElementAt(0, 1, 2.0);
        result.setElementAt(1, 0, 2.0);
        result.setElementAt(0, 2, -1.0);
        result.setElementAt(2, 0, -1.0);
        result.setElementAt(1, 2, 0.5);
        result.setElementAt(2, 1, 0.5);
        return result;
    }
}
