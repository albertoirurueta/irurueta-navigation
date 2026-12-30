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
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for the containment of positions in the regions of {@link PositionWithCovariance}.
 */
class PositionWithCovarianceContainmentTest {

    /**
     * Seed of the random samples.
     */
    private static final long SEED = 1L;

    /**
     * Number of random samples.
     */
    private static final int SAMPLES = 20000;

    /**
     * Number of binomial standard deviations accepted in the fraction of samples inside a region.
     */
    private static final double DEVIATIONS = 4.0;

    /**
     * Confidences of the sampled regions.
     */
    private static final double[] CONFIDENCES = {0.6827, 0.95, 0.99};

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
     * Change of confidence moving a boundary.
     */
    private static final double CONFIDENCE_STEP = 1e-4;

    /**
     * A confidence close to 1.
     */
    private static final double HIGH_CONFIDENCE = 0.999999;

    /**
     * Number of positions of a boundary.
     */
    private static final int POSITIONS = 36;

    /**
     * Number of rows and columns of a covariance.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Number of positions tested against their own ECEF coordinates.
     */
    private static final int NEARBY_POSITIONS = 20000;

    /**
     * A confidence whose region is small.
     */
    private static final double SMALL_CONFIDENCE = 0.01;

    /**
     * Relative tolerance of squared distances.
     */
    private static final double TOLERANCE = 1e-6;

    /**
     * Offset leaving the directions with spread (m).
     */
    private static final double OUT_OF_RANGE = 1e-2;

    /**
     * Lower triangular factor of a full rank NED covariance (m).
     */
    private static final double[][] FULL_RANK = {{300.0, 0.0, 0.0}, {100.0, 200.0, 0.0}, {5.0, -10.0, 20.0}};

    /**
     * Factor of a rank 2 NED covariance (m).
     */
    private static final double[][] RANK_TWO = {{300.0, 0.0, 0.0}, {100.0, 200.0, 0.0}, {50.0, 50.0, 0.0}};

    /**
     * Factor of a rank 1 NED covariance (m).
     */
    private static final double[][] RANK_ONE = {{300.0, 0.0, 0.0}, {100.0, 0.0, 0.0}, {50.0, 0.0, 0.0}};

    /**
     * Factor of a zero covariance.
     */
    private static final double[][] ZERO = new double[3][3];

    /**
     * The fraction of samples of a distribution inside a region is its confidence.
     *
     * @param latitude  latitude in degrees.
     * @param longitude longitude in degrees.
     * @param ecef      true to use ECEF axes.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"41,2,false", "41,2,true", "41,179.999,false", "41,179.999,true", "89.9,10,false",
            "89.9,10,true"})
    void contains_whenSampledFromCovariance_fractionInsideMatchesConfidence(
            final double latitude, final double longitude, final boolean ecef) throws AlgebraException {
        final var value = value(latitude, longitude, FULL_RANK, ecef);
        final var randomizer = new GaussianRandomizer(new Random(SEED), 0.0, 1.0);
        final var inside = new int[CONFIDENCES.length];
        final var insideHorizontally = new int[CONFIDENCES.length];

        for (var i = 0; i < SAMPLES; i++) {
            final var offset = multiply(FULL_RANK,
                    randomizer.nextDouble(), randomizer.nextDouble(), randomizer.nextDouble());
            for (var j = 0; j < CONFIDENCES.length; j++) {
                if (ecef) {
                    final var position = ecefAt(value, offset);
                    inside[j] += value.contains(position, CONFIDENCES[j]) ? 1 : 0;
                    insideHorizontally[j] += value.containsHorizontally(position, CONFIDENCES[j]) ? 1 : 0;
                } else {
                    final var position = nedAt(value, offset);
                    inside[j] += value.contains(position, CONFIDENCES[j]) ? 1 : 0;
                    insideHorizontally[j] += value.containsHorizontally(position, CONFIDENCES[j]) ? 1 : 0;
                }
            }
        }

        for (var j = 0; j < CONFIDENCES.length; j++) {
            final var confidence = CONFIDENCES[j];
            final var delta = DEVIATIONS * Math.sqrt(confidence * (1.0 - confidence) / SAMPLES);
            assertEquals(confidence, (double) inside[j] / SAMPLES, delta);
            assertEquals(confidence, (double) insideHorizontally[j] / SAMPLES, delta);
        }
    }

    /**
     * The mean is inside any region, at zero distance, whatever the rank of the covariance is.
     *
     * @param rank rank of the covariance.
     * @param ecef true to use ECEF axes.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"0,false", "0,true", "1,false", "1,true", "2,false", "2,true", "3,false", "3,true"})
    void contains_whenMean_returnsTrue(final int rank, final boolean ecef) throws AlgebraException {
        final var factor = new double[][][]{ZERO, RANK_ONE, RANK_TWO, FULL_RANK}[rank];
        final var value = value(LATITUDE, LONGITUDE, factor, ecef);
        final var ned = value.getNedPosition();
        final var cartesian = value.getEcefPosition();

        assertEquals(0.0, value.getSquaredMahalanobisDistance(ned), TOLERANCE);
        assertTrue(value.contains(ned, CONFIDENCE));
        assertTrue(value.contains(cartesian, CONFIDENCE));
        assertTrue(value.containsHorizontally(ned, CONFIDENCE));
        assertTrue(value.containsHorizontally(cartesian, CONFIDENCE));
        assertEquals(0.0, value.getSquaredMahalanobisDistance(cartesian), TOLERANCE);
        assertEquals(0.0, value.getHorizontalSquaredMahalanobisDistance(cartesian), TOLERANCE);
        assertEquals(0.0, value.getConfidenceLevel(ned), TOLERANCE);
        assertEquals(0.0, value.getHorizontalConfidenceLevel(ned), TOLERANCE);
    }

    /**
     * Positions of the boundary are inside at a slightly larger confidence, and outside at a slightly smaller one.
     *
     * @param ecef true to use ECEF axes.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void containsHorizontally_whenBoundaryPosition_dependsOnConfidence(final boolean ecef) throws AlgebraException {
        final var value = value(LATITUDE, LONGITUDE, FULL_RANK, ecef);

        for (final var position : value.getBoundary(CONFIDENCE, POSITIONS)) {
            assertTrue(value.containsHorizontally(position, CONFIDENCE + CONFIDENCE_STEP));
            assertFalse(value.containsHorizontally(position, CONFIDENCE - CONFIDENCE_STEP));
            assertEquals(CONFIDENCE, value.getHorizontalConfidenceLevel(position), CONFIDENCE_STEP);
        }
    }

    /**
     * A position given in NED or in ECEF coordinates gives the same answers.
     *
     * @param ecef true to use ECEF axes.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void getSquaredMahalanobisDistance_whenNedOrEcefPosition_returnsSameValue(final boolean ecef)
            throws AlgebraException {
        final var value = value(LATITUDE, LONGITUDE, FULL_RANK, ecef);
        final var ned = nedAt(value, new double[]{400.0, -250.0, 30.0});
        final var cartesian = toEcef(ned);

        final var distance = value.getSquaredMahalanobisDistance(ned);
        final var horizontalDistance = value.getHorizontalSquaredMahalanobisDistance(ned);

        assertEquals(distance, value.getSquaredMahalanobisDistance(cartesian), TOLERANCE * distance);
        assertEquals(horizontalDistance, value.getHorizontalSquaredMahalanobisDistance(cartesian),
                TOLERANCE * horizontalDistance);
        assertEquals(value.getConfidenceLevel(ned), value.getConfidenceLevel(cartesian), TOLERANCE);
        assertEquals(value.getHorizontalConfidenceLevel(ned), value.getHorizontalConfidenceLevel(cartesian),
                TOLERANCE);
        assertEquals(value.contains(ned, CONFIDENCE), value.contains(cartesian, CONFIDENCE));
        assertEquals(value.containsHorizontally(ned, CONFIDENCE),
                value.containsHorizontally(cartesian, CONFIDENCE));
    }

    /**
     * With a singular covariance, positions within its range are measured along its directions.
     *
     * @param rank rank of the covariance.
     * @param ecef true to use ECEF axes.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"1,false", "1,true", "2,false", "2,true"})
    void getSquaredMahalanobisDistance_whenSingularAndWithinRange_returnsFiniteValue(
            final int rank, final boolean ecef) throws AlgebraException {
        final var factor = rank == 1 ? RANK_ONE : RANK_TWO;
        final var value = value(LATITUDE, LONGITUDE, factor, ecef);
        final var offset = multiply(factor, 1.0, rank == 1 ? 0.0 : -0.5, 0.0);
        final var expected = rank == 1 ? 1.0 : 1.25;

        final var position = ecef ? nedOf(ecefAt(value, offset)) : nedAt(value, offset);

        assertEquals(expected, value.getSquaredMahalanobisDistance(position), TOLERANCE);
        assertTrue(value.contains(position, CONFIDENCE));
        assertTrue(value.containsHorizontally(position, CONFIDENCE));
    }

    /**
     * With a singular covariance, positions out of its range are at an infinite distance.
     *
     * @param rank rank of the covariance.
     * @param ecef true to use ECEF axes.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @CsvSource({"0,false", "0,true", "1,false", "1,true", "2,false", "2,true"})
    void getConfidenceLevel_whenSingularAndOutOfRange_returnsOne(final int rank, final boolean ecef)
            throws AlgebraException {
        final var factor = new double[][][]{ZERO, RANK_ONE, RANK_TWO}[rank];
        final var value = value(LATITUDE, LONGITUDE, factor, ecef);
        // normal to the range of the rank 2 covariance, and out of the range of the others
        final var offset = new double[]{-OUT_OF_RANGE, -3.0 * OUT_OF_RANGE, 12.0 * OUT_OF_RANGE};
        final var position = ecef ? ecefAt(value, offset) : toEcef(nedAt(value, offset));

        assertEquals(Double.POSITIVE_INFINITY, value.getSquaredMahalanobisDistance(position));
        assertEquals(1.0, value.getConfidenceLevel(position));
        assertFalse(value.contains(position, HIGH_CONFIDENCE));
        // the horizontal covariance has full rank for rank 2, and otherwise the position is also out of its range
        assertEquals(rank < 2, value.getHorizontalSquaredMahalanobisDistance(position) == Double.POSITIVE_INFINITY);
        assertEquals(rank >= 2, value.containsHorizontally(position, CONFIDENCE));
        assertEquals(rank < 2, value.getHorizontalConfidenceLevel(position) == 1.0);
    }

    /**
     * A position very far from a narrow covariance has a confidence level of 1.
     *
     * @param ecef true to use ECEF axes.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void getConfidenceLevel_whenVeryFar_returnsOne(final boolean ecef) throws AlgebraException {
        final var narrow = new double[][]{{1e-3, 0.0, 0.0}, {0.0, 1e-3, 0.0}, {0.0, 0.0, 1e-3}};
        final var value = value(LATITUDE, LONGITUDE, narrow, ecef);
        final var position = new NEDPosition(Math.toRadians(-LATITUDE), Math.toRadians(LONGITUDE + 90.0), HEIGHT);

        assertEquals(1.0, value.getConfidenceLevel(position), TOLERANCE);
        assertEquals(1.0, value.getHorizontalConfidenceLevel(position), TOLERANCE);
        assertFalse(value.contains(position, HIGH_CONFIDENCE));
    }

    /**
     * Invalid positions are rejected.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void contains_whenInvalidPosition_throwsIllegalArgumentException() throws AlgebraException {
        final var value = value(LATITUDE, LONGITUDE, FULL_RANK, false);
        final var nedPositions = new NEDPosition[]{null, new NEDPosition(Double.NaN, 0.0, 0.0),
                new NEDPosition(0.0, Double.POSITIVE_INFINITY, 0.0), new NEDPosition(0.0, 0.0, Double.NaN),
                new NEDPosition(2.0, 0.0, 0.0), new NEDPosition(0.0, 0.0, -6378137.0),
                new NEDPosition(0.0, 0.0, 1e200)};
        final var ecefPositions = new ECEFPosition[]{null, new ECEFPosition(Double.NaN, 0.0, 0.0),
                new ECEFPosition(0.0, Double.POSITIVE_INFINITY, 0.0), new ECEFPosition(0.0, 0.0, Double.NaN),
                new ECEFPosition(1000.0, 0.0, 0.0), new ECEFPosition(1e200, 0.0, 0.0)};

        for (final var position : nedPositions) {
            assertThrows(IllegalArgumentException.class, () -> value.contains(position, CONFIDENCE));
            assertThrows(IllegalArgumentException.class, () -> value.containsHorizontally(position, CONFIDENCE));
            assertThrows(IllegalArgumentException.class, () -> value.getSquaredMahalanobisDistance(position));
            assertThrows(IllegalArgumentException.class,
                    () -> value.getHorizontalSquaredMahalanobisDistance(position));
            assertThrows(IllegalArgumentException.class, () -> value.getConfidenceLevel(position));
            assertThrows(IllegalArgumentException.class, () -> value.getHorizontalConfidenceLevel(position));
        }
        for (final var position : ecefPositions) {
            assertThrows(IllegalArgumentException.class, () -> value.contains(position, CONFIDENCE));
            assertThrows(IllegalArgumentException.class, () -> value.containsHorizontally(position, CONFIDENCE));
            assertThrows(IllegalArgumentException.class, () -> value.getSquaredMahalanobisDistance(position));
            assertThrows(IllegalArgumentException.class,
                    () -> value.getHorizontalSquaredMahalanobisDistance(position));
            assertThrows(IllegalArgumentException.class, () -> value.getConfidenceLevel(position));
            assertThrows(IllegalArgumentException.class, () -> value.getHorizontalConfidenceLevel(position));
        }
    }

    /**
     * Invalid confidences are rejected.
     *
     * @param confidence invalid confidence.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-0.5, 0.0, 1.0, 1.5, Double.NaN})
    void contains_whenInvalidConfidence_throwsIllegalArgumentException(final double confidence)
            throws AlgebraException {
        final var value = value(LATITUDE, LONGITUDE, FULL_RANK, false);
        final var ned = value.getNedPosition();
        final var cartesian = value.getEcefPosition();

        assertThrows(IllegalArgumentException.class, () -> value.contains(ned, confidence));
        assertThrows(IllegalArgumentException.class, () -> value.contains(cartesian, confidence));
        assertThrows(IllegalArgumentException.class, () -> value.containsHorizontally(ned, confidence));
        assertThrows(IllegalArgumentException.class, () -> value.containsHorizontally(cartesian, confidence));
    }

    /**
     * The position of a value, converted to ECEF coordinates, differs from it by rounding errors only. It must be
     * inside every region, with a finite squared distance and confidence level, whatever the rounding is.
     *
     * @param ecefAxes true for a value having ECEF axes, false for NED axes.
     * @throws AlgebraException if a matrix cannot be built.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void contains_whenOwnPositionIsGivenAsEcef_returnsTrue(final boolean ecefAxes) throws AlgebraException {
        final var random = new Random(SEED);
        final var covariance = Matrix.identity(DIMENSIONS, DIMENSIONS);
        for (var i = 0; i < NEARBY_POSITIONS; i++) {
            final var position = new NEDPosition((random.nextDouble() - 0.5) * 3.0, (random.nextDouble() - 0.5) * 6.0,
                    random.nextDouble() * 1000.0);
            final var ned = new PositionWithCovariance(position, covariance);
            final var value = ecefAxes ? ned.toEcef() : ned;
            final var cartesian = toEcef(position);

            assertEquals(0.0, value.getSquaredMahalanobisDistance(cartesian), TOLERANCE);
            assertEquals(0.0, value.getHorizontalSquaredMahalanobisDistance(cartesian), TOLERANCE);
            assertEquals(0.0, value.getConfidenceLevel(cartesian), TOLERANCE);
            assertTrue(value.contains(cartesian, SMALL_CONFIDENCE));
            assertTrue(value.containsHorizontally(cartesian, SMALL_CONFIDENCE));
        }
    }

    /**
     * Two positions a few ulps apart, for which the inverse geodesic problem used to return NaN with the WGS84
     * instance, are inside the region of each other.
     *
     * @throws AlgebraException if a matrix cannot be built.
     */
    @Test
    void contains_whenPositionsAreAlmostCoincident_returnsTrue() throws AlgebraException {
        final var first = new NEDPosition(0.8786074963029752, 2.756151012386872, 100.0);
        final var second = new NEDPosition(0.8786074963029753, 2.7561510123868707, 100.0);
        final var value = new PositionWithCovariance(first, Matrix.identity(DIMENSIONS, DIMENSIONS));

        assertEquals(0.0, value.getSquaredMahalanobisDistance(second), TOLERANCE);
        assertEquals(0.0, value.getConfidenceLevel(second), TOLERANCE);
        assertTrue(value.contains(second, SMALL_CONFIDENCE));
        assertTrue(value.containsHorizontally(second, SMALL_CONFIDENCE));
    }

    /**
     * Creates a value whose NED covariance is a factor times its transpose.
     *
     * @param latitude  latitude in degrees.
     * @param longitude longitude in degrees.
     * @param factor    3x3 factor of the covariance.
     * @param ecef      true to use ECEF axes.
     * @return the value.
     * @throws AlgebraException if a matrix cannot be built.
     */
    private static PositionWithCovariance value(
            final double latitude, final double longitude, final double[][] factor, final boolean ecef)
            throws AlgebraException {
        final var matrix = new Matrix(factor.length, factor.length);
        for (var i = 0; i < factor.length; i++) {
            for (var j = 0; j < factor.length; j++) {
                matrix.setElementAt(i, j, factor[i][j]);
            }
        }
        final var covariance = matrix.multiplyAndReturnNew(matrix.transposeAndReturnNew());
        final var result = new PositionWithCovariance(
                new NEDPosition(Math.toRadians(latitude), Math.toRadians(longitude), HEIGHT), covariance);
        return ecef ? result.toEcef() : result;
    }

    /**
     * Multiplies a factor of a covariance by a vector.
     *
     * @param factor 3x3 factor.
     * @param values values of the vector.
     * @return the product.
     */
    private static double[] multiply(final double[][] factor, final double... values) {
        final var result = new double[values.length];
        for (var i = 0; i < values.length; i++) {
            for (var j = 0; j < values.length; j++) {
                result[i] += factor[i][j] * values[j];
            }
        }
        return result;
    }

    /**
     * Creates the position having a geodesic residual from the mean.
     *
     * @param value  value having the mean.
     * @param offset north, east and down residuals (m).
     * @return the position.
     */
    private static NEDPosition nedAt(final PositionWithCovariance value, final double[] offset) {
        final var mean = value.getNedPosition();
        final var data = Geodesic.WGS84.destination(mean.getLatitude(), mean.getLongitude(),
                Math.atan2(offset[1], offset[0]), Math.hypot(offset[0], offset[1]));
        return new NEDPosition(data.getEndLatitude(), data.getEndLongitude(), mean.getHeight() - offset[2]);
    }

    /**
     * Creates the position having a Cartesian residual from the mean.
     *
     * @param value  value having the mean.
     * @param offset residual in the NED axes at the mean (m).
     * @return the position.
     */
    private static ECEFPosition ecefAt(final PositionWithCovariance value, final double[] offset) {
        final var mean = value.getNedPosition();
        final var rotation = CoordinateTransformation.nedToEcefMatrix(mean.getLatitude(), mean.getLongitude());
        final var cartesian = value.getEcefPosition();
        final var coordinates = new double[]{cartesian.getX(), cartesian.getY(), cartesian.getZ()};
        for (var i = 0; i < coordinates.length; i++) {
            for (var j = 0; j < offset.length; j++) {
                coordinates[i] += rotation.getElementAt(i, j) * offset[j];
            }
        }
        return new ECEFPosition(coordinates[0], coordinates[1], coordinates[2]);
    }

    /**
     * Converts a position into ECEF coordinates.
     *
     * @param position position to be converted.
     * @return the converted position.
     */
    private static ECEFPosition toEcef(final NEDPosition position) {
        final var result = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, result);
        return result;
    }

    /**
     * Converts a position into NED coordinates.
     *
     * @param position position to be converted.
     * @return the converted position.
     */
    private static NEDPosition nedOf(final ECEFPosition position) {
        final var result = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(position, result);
        return result;
    }
}
