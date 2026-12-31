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

import com.irurueta.algebra.Matrix;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionCovarianceConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PositionAccumulator}.
 */
class PositionAccumulatorTest {

    /**
     * Seed of random generators.
     */
    private static final long SEED = 61L;

    /**
     * Relative error of the results equal to those of {@link PositionAverager}.
     */
    private static final double RELATIVE_ERROR = 1e-9;

    /**
     * Error of position comparisons, in meters.
     */
    private static final double POSITION_ERROR = 1e-6;

    /**
     * Number of positions of the comparisons with the geodesic method.
     */
    private static final int SURFACE_SAMPLES = 200000;

    /**
     * Number of positions used to recover a covariance.
     */
    private static final int SAMPLES = 20000;

    /**
     * Number of positions of the numerical stability test.
     */
    private static final int MANY_SAMPLES = 1000000;

    /**
     * Latitude of the center of the clouds of positions, in degrees.
     */
    private static final double LATITUDE = 41.4;

    /**
     * Longitude of the center of the clouds of positions, in degrees.
     */
    private static final double LONGITUDE = 2.2;

    /**
     * Height of the center of the clouds of positions, in meters.
     */
    private static final double HEIGHT = 100.0;

    /**
     * Down standard deviation, in meters.
     */
    private static final double SIGMA_DOWN = 5.0;

    /**
     * Number of rows and columns of a covariance.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Height, in meters, placing a position at latitude zero within 43 km of the center of the Earth.
     */
    private static final double HEIGHT_NEAR_EARTH_CENTER = -6360000.0;

    /**
     * Positions hundreds of kilometers apart.
     */
    private static final List<NEDPosition> REGION = List.of(
            degrees(41.39, 2.17, 12.0), degrees(40.42, -3.70, 650.0), degrees(43.60, 1.44, 150.0),
            degrees(39.47, -0.38, 15.0));

    /**
     * Weights of {@link #REGION}.
     */
    private static final double[] WEIGHTS = {1.0, 3.5, 0.25, 2.0};

    /**
     * A new accumulator is empty and unbiased.
     */
    @Test
    void constructor_whenCalled_isEmptyAndUnbiased() throws Exception {
        final var accumulator = new PositionAccumulator();

        assertTrue(accumulator.isUnbiasedCovariance());
        assertEmpty(accumulator);
    }

    /**
     * A copy has the same contents and settings, and it is independent.
     */
    @Test
    void constructor_whenCopying_copiesContentsAndSettings() throws Exception {
        final var accumulator = accumulate(REGION, WEIGHTS);
        accumulator.setUnbiasedCovariance(false);

        final var result = new PositionAccumulator(accumulator);

        assertFalse(result.isUnbiasedCovariance());
        assertEquals(accumulator.getCount(), result.getCount());
        assertEquals(accumulator.getSumOfWeights(), result.getSumOfWeights());
        assertTrue(accumulator.getCovariance().equals(result.getCovariance(), 0.0));
        assertEquals(0.0, distance(accumulator.getCentroid(), result.getCentroid()));

        result.add(REGION.getFirst());
        assertEquals(accumulator.getCount() + 1, result.getCount());
        assertTrue(new PositionAccumulator(new PositionAccumulator()).isEmpty());
    }

    /**
     * A copy of null is rejected.
     */
    @Test
    void constructor_whenNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new PositionAccumulator(null));
    }

    /**
     * The centroid and its covariance are those of the ECEF method.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void getCentroidCovariance_whenCompared_matchesEcefMethod(final boolean unbiased) throws Exception {
        final var averager = PositionAverager.builder().positions(REGION).weights(WEIGHTS)
                .method(PositionAveragingMethod.ECEF).unbiasedCovariance(unbiased).build();
        averager.estimate();
        final var accumulator = accumulate(REGION, WEIGHTS);
        accumulator.setUnbiasedCovariance(unbiased);

        assertEquals(REGION.size(), accumulator.getCount());
        assertEquals(6.75, accumulator.getSumOfWeights(), RELATIVE_ERROR);
        final var centroid = averager.getAverageEcefPosition();
        assertEquals(0.0, distance(centroid, accumulator.getCentroid()), RELATIVE_ERROR * centroid.getNorm());
        assertSamePosition(averager.getAveragePosition(), accumulator.getCentroidPosition());
        assertRelative(averager.getCovariance(), accumulator.getCentroidCovariance());
        assertRelative(averager.getEcefCovariance(), accumulator.getEcefCovariance());
        assertEquals(averager.getMeanResultantLength(), accumulator.getMeanResultantLength(), RELATIVE_ERROR);
        assertRelative(averager.getAverageCovariance(),
                accumulator.getCentroidCovariance().multiplyByScalarAndReturnNew(accumulator.meanFactor()));
    }

    /**
     * The n-vector mean is that of the N_VECTOR method.
     */
    @Test
    void getNVectorAveragePosition_whenCompared_matchesNVectorMethod() throws Exception {
        final var averager = PositionAverager.builder().positions(REGION).weights(WEIGHTS)
                .method(PositionAveragingMethod.N_VECTOR).build();
        averager.estimate();

        final var accumulator = accumulate(REGION, WEIGHTS);

        assertSamePosition(averager.getAveragePosition(), accumulator.getNVectorAveragePosition());
    }

    /**
     * The surface mean and covariance stay close to the geodesic ones. Tolerances are three times the measured errors
     * documented in the class.
     */
    @ParameterizedTest
    @CsvSource({
        "10, 3e-6, 1e-4",
        "1000, 2e-5, 1e-4",
        "10000, 2e-3, 1e-4",
        "100000, 1.5, 6e-3"
    })
    void getCovariance_whenCompared_staysCloseToGeodesicMethod(
            final double sigmaEast, final double meanError, final double covarianceError) throws Exception {
        final var positions = cloud(SURFACE_SAMPLES, 3.0 * sigmaEast, sigmaEast, SIGMA_DOWN, 0.0, SEED);
        final var averager = PositionAverager.builder().positions(positions).build();
        averager.estimate();

        final var accumulator = new PositionAccumulator();
        positions.forEach(accumulator::add);

        final var mean = accumulator.getAveragePosition();
        assertEquals(0.0, Geodesic.WGS84.inverse(averager.getAveragePosition(), mean).getDistanceMeters(), meanError);
        assertEquals(averager.getAveragePosition().getHeight(), mean.getHeight(), POSITION_ERROR);
        final var expected = averager.getCovariance();
        final var covariance = accumulator.getCovariance();
        final var horizontal = expected.getSubmatrix(0, 0, 1, 1);
        final var difference = covariance.getSubmatrix(0, 0, 1, 1).subtractAndReturnNew(horizontal);
        assertEquals(0.0, frobenius(difference) / frobenius(horizontal), covarianceError);
        assertEquals(expected.getElementAt(2, 2), covariance.getElementAt(2, 2),
                RELATIVE_ERROR * expected.getElementAt(2, 2));
        assertSymmetric(covariance);
    }

    /**
     * Cross terms with the height are recovered, while rotating the ECEF covariance leaks the curvature of the Earth
     * into the down axis.
     */
    @Test
    void getCovariance_whenHeightIsCorrelated_recoversCrossTerms() throws Exception {
        final var sigmaNorth = 3000.0;
        final var sigmaEast = 1000.0;
        final var sigmaDown = 0.5;
        final var correlation = 0.5;
        final var positions = cloud(SAMPLES, sigmaNorth, sigmaEast, sigmaDown, correlation, SEED);

        final var accumulator = new PositionAccumulator();
        positions.forEach(accumulator::add);

        final var covariance = accumulator.getCovariance();
        assertEquals(correlation * sigmaNorth * sigmaDown, covariance.getElementAt(0, 2),
                0.05 * sigmaNorth * sigmaDown);
        assertEquals(0.0, covariance.getElementAt(1, 2), 0.05 * sigmaEast * sigmaDown);
        assertEquals(sigmaDown * sigmaDown, covariance.getElementAt(2, 2), 0.05 * sigmaDown * sigmaDown);
        assertSymmetric(covariance);

        final var mean = accumulator.getAveragePosition();
        final var rotated = accumulator.getEcefCovariance();
        ECEFtoNEDPositionCovarianceConverter.convertCovarianceECEFtoNED(mean.getLatitude(), mean.getLongitude(),
                rotated, rotated);
        assertTrue(rotated.getElementAt(2, 2) > 3.0 * sigmaDown * sigmaDown);
    }

    /**
     * A million positions of a small cluster recover its covariance, so rounding errors do not accumulate.
     */
    @Test
    void getCovariance_whenManyPositions_recoversCovariance() throws Exception {
        final var sigma = 10.0;
        final var randomizer = new GaussianRandomizer(new Random(SEED));
        final var accumulator = new PositionAccumulator();
        final var center = degrees(LATITUDE, LONGITUDE, HEIGHT);
        final var position = new NEDPosition();
        final var meridianStep = 1.0 / Geodesic.WGS84.getMajorRadius();

        for (var i = 0; i < MANY_SAMPLES; i++) {
            position.setCoordinates(center.getLatitude() + meridianStep * sigma * randomizer.nextDouble(),
                    center.getLongitude()
                            + meridianStep * sigma * randomizer.nextDouble() / Math.cos(center.getLatitude()),
                    center.getHeight() + sigma * randomizer.nextDouble());
            accumulator.add(position);
        }

        // radii of curvature at the center, relative to the major radius used to generate the positions
        final var flattening = Geodesic.WGS84.getFlattening();
        final var squaredEccentricity = flattening * (2.0 - flattening);
        final var sin = Math.sin(center.getLatitude());
        final var denominator = 1.0 - squaredEccentricity * sin * sin;
        final var transverse = 1.0 / Math.sqrt(denominator) + HEIGHT / Geodesic.WGS84.getMajorRadius();
        final var meridian = (1.0 - squaredEccentricity) / Math.pow(denominator, 1.5)
                + HEIGHT / Geodesic.WGS84.getMajorRadius();
        final var expected = new double[]{
            sigma * sigma * meridian * meridian, sigma * sigma * transverse * transverse, sigma * sigma};
        final var covariance = accumulator.getCovariance();
        assertEquals(MANY_SAMPLES, accumulator.getCount());
        for (var i = 0; i < DIMENSIONS; i++) {
            assertEquals(expected[i], covariance.getElementAt(i, i), 0.01 * expected[i]);
        }
    }

    /**
     * Weights act as repetitions of positions, and only their ratios matter for the population covariance.
     */
    @Test
    void add_whenWeighted_matchesRepeatedPositions() throws Exception {
        final var weighted = new PositionAccumulator();
        weighted.add(REGION.get(0), 1.0);
        weighted.add(REGION.get(1), 3.0);
        weighted.setUnbiasedCovariance(false);
        final var repeated = accumulate(List.of(REGION.get(0), REGION.get(1), REGION.get(1), REGION.get(1)), null);
        repeated.setUnbiasedCovariance(false);

        assertSamePosition(repeated.getAveragePosition(), weighted.getAveragePosition());
        assertRelative(repeated.getCovariance(), weighted.getCovariance());
        assertEquals(2, weighted.getCount());
        assertEquals(4.0, weighted.getSumOfWeights());
        assertEquals(10.0 / 16.0, weighted.meanFactor(), RELATIVE_ERROR);
        assertEquals(4.0, weighted.normalization());
        weighted.setUnbiasedCovariance(true);
        assertEquals(4.0 - 10.0 / 4.0, weighted.normalization(), RELATIVE_ERROR);
    }

    /**
     * The unbiased covariance of two positions does not depend on their weights, also when they are so different that a
     * naive normalization cancels, or so large that their squares overflow.
     */
    @ParameterizedTest
    @CsvSource({"1.0, 1e-20", "1e-20, 1.0", "1e200, 1e200"})
    void getCentroidCovariance_whenWeightsAreExtreme_equalsEqualWeights(final double first, final double second)
            throws Exception {
        final var positions = REGION.subList(0, 2);
        final var expected = accumulate(positions, null);

        final var accumulator = accumulate(positions, new double[]{first, second});

        assertRelative(expected.getEcefCovariance(), accumulator.getEcefCovariance());
    }

    /**
     * The unbiased covariance is the population one times N / (N - 1), and the covariance of the mean is the covariance
     * divided by N.
     */
    @Test
    void getAverageCovariance_whenUnitWeights_dividesByCount() throws Exception {
        final var accumulator = accumulate(REGION, null);
        final var unbiased = accumulator.getCovariance();
        final var average = accumulator.getAverageCovariance();
        final var ecef = accumulator.getEcefCovariance();

        accumulator.setUnbiasedCovariance(false);

        final var size = REGION.size();
        assertRelative(accumulator.getCovariance().multiplyByScalarAndReturnNew((double) size / (size - 1)),
                unbiased);
        assertRelative(accumulator.getEcefCovariance().multiplyByScalarAndReturnNew((double) size / (size - 1)),
                ecef);
        assertRelative(unbiased.multiplyByScalarAndReturnNew(1.0 / size), average);
    }

    /**
     * The values with covariance are built from the surface results.
     */
    @Test
    void getPositionWithCovariance_whenNotEmpty_returnsSurfaceResults() throws Exception {
        final var accumulator = accumulate(REGION, WEIGHTS);

        final var result = accumulator.getPositionWithCovariance();
        final var average = accumulator.getPositionWithAverageCovariance();

        assertSamePosition(accumulator.getAveragePosition(), result.getNedPosition());
        assertRelative(accumulator.getCovariance(), result.getNedCovariance());
        assertSamePosition(accumulator.getAveragePosition(), average.getNedPosition());
        assertRelative(accumulator.getAverageCovariance(), average.getNedCovariance());
        final var ecef = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(accumulator.getAveragePosition(), ecef);
        assertEquals(0.0, distance(ecef, accumulator.getAverageEcefPosition()), POSITION_ERROR);
    }

    /**
     * A single position is its own mean, with zero covariances.
     */
    @Test
    void getCovariance_whenOnePosition_isZero() throws Exception {
        final var accumulator = new PositionAccumulator();
        final var position = REGION.getFirst();

        accumulator.add(position, 2.0);

        assertSamePosition(position, accumulator.getAveragePosition());
        assertSamePosition(position, accumulator.getCentroidPosition());
        assertSamePosition(position, accumulator.getNVectorAveragePosition());
        assertEquals(1.0, accumulator.getMeanResultantLength(), RELATIVE_ERROR);
        final var zero = new Matrix(DIMENSIONS, DIMENSIONS);
        assertTrue(zero.equals(accumulator.getCovariance(), 0.0));
        assertTrue(zero.equals(accumulator.getAverageCovariance(), 0.0));
        assertTrue(zero.equals(accumulator.getEcefCovariance(), 0.0));
        assertTrue(zero.equals(accumulator.getCentroidCovariance(), 0.0));
    }

    /**
     * Positions of zero weight are neither counted nor accumulated.
     */
    @Test
    void add_whenWeightIsZero_ignoresPosition() throws Exception {
        final var accumulator = new PositionAccumulator();

        accumulator.add(REGION.getFirst(), 0.0);
        accumulator.add(ecef(REGION.get(1)), 0.0);

        assertEmpty(accumulator);
    }

    /**
     * Positions given in ECEF coordinates give the same results.
     */
    @Test
    void add_whenEcefPositions_matchesNedPositions() throws Exception {
        final var expected = accumulate(REGION, WEIGHTS);
        final var accumulator = new PositionAccumulator();

        for (var i = 0; i < REGION.size(); i++) {
            accumulator.add(ecef(REGION.get(i)), WEIGHTS[i]);
        }

        assertSamePosition(expected.getAveragePosition(), accumulator.getAveragePosition());
        assertSamePosition(expected.getNVectorAveragePosition(), accumulator.getNVectorAveragePosition());
        assertRelative(expected.getCovariance(), accumulator.getCovariance());
        accumulator.add(ecef(REGION.getFirst()));
        assertEquals(REGION.size() + 1, accumulator.getCount());
    }

    /**
     * Antipodal positions have no mean.
     */
    @Test
    void getAveragePosition_whenPositionsAreAntipodal_throwsPositionAveragingException() {
        final var accumulator = accumulate(List.of(degrees(0.0, 0.0, 0.0), degrees(0.0, 180.0, 0.0)), null);

        assertThrows(PositionAveragingException.class, accumulator::getCentroid);
        assertThrows(PositionAveragingException.class, accumulator::getCentroidPosition);
        assertThrows(PositionAveragingException.class, accumulator::getCentroidCovariance);
        assertThrows(PositionAveragingException.class, accumulator::getNVectorAveragePosition);
        assertThrows(PositionAveragingException.class, accumulator::getAveragePosition);
        assertThrows(PositionAveragingException.class, accumulator::getAverageEcefPosition);
        assertThrows(PositionAveragingException.class, accumulator::getCovariance);
        assertThrows(PositionAveragingException.class, accumulator::getAverageCovariance);
        assertThrows(PositionAveragingException.class, accumulator::getPositionWithCovariance);
        assertThrows(PositionAveragingException.class, accumulator::getPositionWithAverageCovariance);
        assertEquals(2, accumulator.getCount());
    }

    /**
     * Invalid NED positions and weights are rejected without changing the contents.
     */
    @Test
    void add_whenNedArgumentsAreInvalid_throwsIllegalArgumentException() {
        final var accumulator = new PositionAccumulator();
        final var position = REGION.getFirst();

        assertThrows(IllegalArgumentException.class, () -> accumulator.add((NEDPosition) null));
        for (final var invalid : List.of(new NEDPosition(Double.NaN, 0.0, 0.0),
                new NEDPosition(0.0, Double.POSITIVE_INFINITY, 0.0), new NEDPosition(0.0, 0.0, Double.NaN),
                new NEDPosition(2.0, 0.0, 0.0), new NEDPosition(-2.0, 0.0, 0.0))) {
            assertThrows(IllegalArgumentException.class, () -> accumulator.add(invalid));
        }
        for (final var weight : new double[]{-1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> accumulator.add(position, weight));
        }
        assertTrue(accumulator.isEmpty());

        accumulator.add(position, Double.MAX_VALUE);
        assertThrows(IllegalArgumentException.class, () -> accumulator.add(position, Double.MAX_VALUE));
        assertThrows(IllegalArgumentException.class, () -> accumulator.merge(accumulator));
        assertEquals(1, accumulator.getCount());
    }

    /**
     * Invalid ECEF positions are rejected.
     */
    @Test
    void add_whenEcefArgumentsAreInvalid_throwsIllegalArgumentException() {
        final var accumulator = new PositionAccumulator();

        assertThrows(IllegalArgumentException.class, () -> accumulator.add((ECEFPosition) null));
        for (final var invalid : List.of(new ECEFPosition(), new ECEFPosition(Double.NaN, 0.0, 0.0),
                new ECEFPosition(Double.POSITIVE_INFINITY, 0.0, 0.0), ecef(degrees(0.0, 0.0,
                        HEIGHT_NEAR_EARTH_CENTER)))) {
            assertThrows(IllegalArgumentException.class, () -> accumulator.add(invalid));
        }
        final var position = ecef(REGION.getFirst());
        assertThrows(IllegalArgumentException.class, () -> accumulator.add(position, -1.0));
        assertTrue(accumulator.isEmpty());
    }

    /**
     * A reset accumulator is empty, keeps its settings and can be used again.
     */
    @Test
    void reset_whenNotEmpty_removesPositionsAndKeepsSettings() throws Exception {
        final var accumulator = accumulate(REGION, WEIGHTS);
        accumulator.setUnbiasedCovariance(false);

        accumulator.reset();

        assertEmpty(accumulator);
        assertFalse(accumulator.isUnbiasedCovariance());
        for (var i = 0; i < REGION.size(); i++) {
            accumulator.add(REGION.get(i), WEIGHTS[i]);
        }
        final var expected = accumulate(REGION, WEIGHTS);
        expected.setUnbiasedCovariance(false);
        assertSamePosition(expected.getAveragePosition(), accumulator.getAveragePosition());
        assertRelative(expected.getCovariance(), accumulator.getCovariance());
    }

    /**
     * Checks that an accumulator has no contents.
     *
     * @param accumulator accumulator to be checked.
     * @throws PositionAveragingException never, because it is empty.
     */
    private static void assertEmpty(final PositionAccumulator accumulator) throws PositionAveragingException {
        assertTrue(accumulator.isEmpty());
        assertEquals(0, accumulator.getCount());
        assertEquals(0.0, accumulator.getSumOfWeights());
        assertEquals(0.0, accumulator.meanFactor());
        assertEquals(0.0, accumulator.normalization());
        assertTrue(Double.isNaN(accumulator.getMeanResultantLength()));
        assertNull(accumulator.getCentroid());
        assertNull(accumulator.getCentroidPosition());
        assertNull(accumulator.getEcefCovariance());
        assertNull(accumulator.getCentroidCovariance());
        assertNull(accumulator.getNVectorAveragePosition());
        assertNull(accumulator.getAveragePosition());
        assertNull(accumulator.getAverageEcefPosition());
        assertNull(accumulator.getCovariance());
        assertNull(accumulator.getAverageCovariance());
        assertNull(accumulator.getPositionWithCovariance());
        assertNull(accumulator.getPositionWithAverageCovariance());
    }

    /**
     * Checks that two positions are the same.
     *
     * @param expected expected position.
     * @param actual   actual position.
     */
    private static void assertSamePosition(final NEDPosition expected, final NEDPosition actual) {
        assertEquals(0.0, distance(ecef(expected), ecef(actual)), POSITION_ERROR);
    }

    /**
     * Checks that two matrices are equal relative to the largest element of the expected one.
     *
     * @param expected expected matrix.
     * @param actual   actual matrix.
     * @throws Exception if matrices have different sizes.
     */
    private static void assertRelative(final Matrix expected, final Matrix actual) throws Exception {
        final var difference = actual.subtractAndReturnNew(expected);
        assertEquals(0.0, frobenius(difference), RELATIVE_ERROR * frobenius(expected));
    }

    /**
     * Checks that a 3x3 matrix is exactly symmetric.
     *
     * @param matrix matrix to be checked.
     */
    private static void assertSymmetric(final Matrix matrix) {
        for (var row = 0; row < DIMENSIONS; row++) {
            for (var column = 0; column < row; column++) {
                assertEquals(matrix.getElementAt(row, column), matrix.getElementAt(column, row));
            }
        }
    }

    /**
     * Computes the Frobenius norm of a matrix.
     *
     * @param matrix matrix.
     * @return its norm.
     */
    private static double frobenius(final Matrix matrix) {
        var result = 0.0;
        for (var row = 0; row < matrix.getRows(); row++) {
            for (var column = 0; column < matrix.getColumns(); column++) {
                result = Math.hypot(result, matrix.getElementAt(row, column));
            }
        }
        return result;
    }

    /**
     * Gets the distance between two ECEF positions.
     *
     * @param first  first position.
     * @param second second position.
     * @return the distance in meters.
     */
    private static double distance(final ECEFPosition first, final ECEFPosition second) {
        return first.getPosition().distanceTo(second.getPosition());
    }

    /**
     * Converts a position to ECEF coordinates.
     *
     * @param position position to be converted.
     * @return a new ECEF position.
     */
    private static ECEFPosition ecef(final NEDPosition position) {
        final var result = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, result);
        return result;
    }

    /**
     * Builds a position from degrees.
     *
     * @param latitude  latitude in degrees.
     * @param longitude longitude in degrees.
     * @param height    height in meters.
     * @return a new position.
     */
    private static NEDPosition degrees(final double latitude, final double longitude, final double height) {
        return new NEDPosition(Math.toRadians(latitude), Math.toRadians(longitude), height);
    }

    /**
     * Accumulates positions.
     *
     * @param positions positions to be accumulated.
     * @param weights   their weights, or null for unit ones.
     * @return a new accumulator.
     */
    private static PositionAccumulator accumulate(final List<NEDPosition> positions, final double[] weights) {
        final var result = new PositionAccumulator();
        for (var i = 0; i < positions.size(); i++) {
            result.add(positions.get(i), weights != null ? weights[i] : 1.0);
        }
        return result;
    }

    /**
     * Generates normally distributed positions around the center, by solving direct geodesic problems.
     *
     * @param size        number of positions.
     * @param sigmaNorth  north standard deviation, in meters.
     * @param sigmaEast   east standard deviation, in meters.
     * @param sigmaDown   down standard deviation, in meters.
     * @param correlation correlation between the north and down offsets.
     * @param seed        seed of the random generator.
     * @return the positions.
     */
    private static List<NEDPosition> cloud(
            final int size, final double sigmaNorth, final double sigmaEast, final double sigmaDown,
            final double correlation, final long seed) {
        final var randomizer = new GaussianRandomizer(new Random(seed));
        final var center = degrees(LATITUDE, LONGITUDE, HEIGHT);
        final var result = new ArrayList<NEDPosition>(size);
        for (var i = 0; i < size; i++) {
            final var first = randomizer.nextDouble();
            final var north = sigmaNorth * first;
            final var east = sigmaEast * randomizer.nextDouble();
            final var down = sigmaDown * (correlation * first
                    + Math.sqrt(1.0 - correlation * correlation) * randomizer.nextDouble());
            final var destination = Geodesic.WGS84.destination(center.getLatitude(), center.getLongitude(),
                    Math.atan2(east, north), Math.hypot(north, east));
            result.add(new NEDPosition(destination.getEndLatitude(), destination.getEndLongitude(), HEIGHT - down));
        }
        return result;
    }
}
