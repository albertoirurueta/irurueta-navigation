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
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.FrameType;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for the covariances of {@link PositionAverager}.
 */
class PositionAveragerCovarianceTest {

    /**
     * Seed of random generators.
     */
    private static final long SEED = 48L;

    /**
     * Tolerance of matrix comparisons, for covariances up to about 1e11 square meters.
     */
    private static final double MATRIX_ERROR = 1e-3;

    /**
     * Number of rows and columns of a covariance.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Number of samples used to recover a covariance.
     */
    private static final int SAMPLES = 20000;

    /**
     * North standard deviation, in meters.
     */
    private static final double SIGMA_NORTH = 30.0;

    /**
     * East standard deviation, in meters.
     */
    private static final double SIGMA_EAST = 10.0;

    /**
     * Down standard deviation, in meters.
     */
    private static final double SIGMA_DOWN = 5.0;

    /**
     * North-east correlation.
     */
    private static final double CORRELATION = 0.5;

    /**
     * Tolerance of position comparisons, in meters.
     */
    private static final double POSITION_ERROR = 1e-6;

    /**
     * Confidence of the compared accuracies.
     */
    private static final double CONFIDENCE = 0.95;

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
     * A known covariance is recovered at mid latitudes, next to the antimeridian and next to a pole.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getCovariance_whenPositionsHaveKnownCovariance_recoversIt(final PositionAveragingMethod method)
            throws Exception {
        final var sigmas = new double[]{SIGMA_NORTH, SIGMA_EAST, SIGMA_DOWN};
        for (final var center : List.of(degrees(41.0, 2.0, 100.0), degrees(41.0, 180.0, 100.0),
                degrees(89.9, 30.0, 100.0))) {
            final var covariance = estimate(samples(center), method).getCovariance();

            for (var row = 0; row < DIMENSIONS; row++) {
                for (var column = 0; column < DIMENSIONS; column++) {
                    var expected = row == column ? sigmas[row] * sigmas[column] : 0.0;
                    if (row + column == 1) {
                        expected = CORRELATION * sigmas[row] * sigmas[column];
                    }
                    assertEquals(expected, covariance.getElementAt(row, column),
                            0.05 * sigmas[row] * sigmas[column]);
                }
            }
        }
    }

    /**
     * The ECEF covariance is the rotation of the NED one.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getEcefCovariance_whenEstimated_returnsRotatedCovariance(final PositionAveragingMethod method)
            throws Exception {
        final var averager = estimate(REGION, method);
        final var covariance = averager.getCovariance();
        final var mean = averager.getAveragePosition();
        final var c = CoordinateTransformation.ecefToNedMatrix(mean.getLatitude(), mean.getLongitude());

        final var result = averager.getEcefCovariance();

        final var expected = c.transposeAndReturnNew().multiplyAndReturnNew(covariance).multiplyAndReturnNew(c);
        assertTrue(expected.equals(result, 1e-3));
        assertEquals(trace(covariance), trace(result), 1e-3);
        assertSymmetric(result);
        assertSymmetric(covariance);
    }

    /**
     * For unit weights the unbiased covariance is the population one times N / (N - 1), and the covariance of the mean
     * is the covariance divided by N.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getCovariance_whenUnbiased_scalesPopulationCovariance(final PositionAveragingMethod method)
            throws Exception {
        final var averager = estimate(REGION, method);
        final var unbiased = averager.getCovariance();
        final var averageCovariance = averager.getAverageCovariance();
        averager.setUnbiasedCovariance(false);

        averager.estimate();

        final var population = averager.getCovariance();
        final var size = REGION.size();
        assertTrue(population.multiplyByScalarAndReturnNew((double) size / (size - 1))
                .equals(unbiased, MATRIX_ERROR));
        assertTrue(unbiased.multiplyByScalarAndReturnNew(1.0 / size).equals(averageCovariance, MATRIX_ERROR));
    }

    /**
     * Integer weights are the same as repeating positions in the population covariance.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getCovariance_whenWeightsAreIntegers_matchesRepeatedPositions(final PositionAveragingMethod method)
            throws Exception {
        final var repeated = List.of(REGION.get(0), REGION.get(1), REGION.get(1), REGION.get(1));
        final var expected = PositionAverager.builder().positions(repeated).method(method)
                .unbiasedCovariance(false).build();
        final var averager = PositionAverager.builder().positions(REGION.subList(0, 2))
                .weights(new double[]{1.0, 3.0}).method(method).unbiasedCovariance(false).build();

        expected.estimate();
        averager.estimate();

        assertTrue(expected.getCovariance().equals(averager.getCovariance(), 1e-2));
        assertTrue(averager.getCovariance().multiplyByScalarAndReturnNew(10.0 / 16.0)
                .equals(averager.getAverageCovariance(), MATRIX_ERROR));
    }

    /**
     * A single position has zero covariances and accuracies.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getCovariance_whenOnePosition_returnsZeroMatrices(final PositionAveragingMethod method) throws Exception {
        final var zero = new Matrix(DIMENSIONS, DIMENSIONS);
        for (final var unbiased : new boolean[]{true, false}) {
            final var averager = PositionAverager.builder().positions(REGION.subList(0, 1)).method(method)
                    .unbiasedCovariance(unbiased).build();

            averager.estimate();

            assertEquals(zero, averager.getCovariance());
            assertEquals(zero, averager.getEcefCovariance());
            assertEquals(zero, averager.getAverageCovariance());
            assertEquals(zero, averager.getCurvilinearCovariance());
            assertEquals(0.0, averager.getAccuracy3D().getSmallestAccuracyMeters());
            assertEquals(0.0, averager.getHorizontalAccuracy().getLargestAccuracyMeters());
        }
    }

    /**
     * Identical heights give a degenerate 3D accuracy.
     */
    @ParameterizedTest
    @EnumSource(value = PositionAveragingMethod.class, names = {"N_VECTOR", "GEODESIC"})
    void getAccuracy3D_whenHeightsAreIdentical_hasZeroSmallestAccuracy(final PositionAveragingMethod method)
            throws Exception {
        final var positions = REGION.stream()
                .map(p -> new NEDPosition(p.getLatitude(), p.getLongitude(), 100.0)).toList();

        final var averager = estimate(positions, method);

        assertEquals(0.0, averager.getAccuracy3D().getSmallestAccuracyMeters(), 1e-6);
        assertTrue(averager.getAccuracy3D().getLargestAccuracyMeters() > 0.0);
    }

    /**
     * Accuracies accept the covariances, including singular ones.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getAccuracy3D_whenFewRandomPositions_acceptsCovariance(final PositionAveragingMethod method)
            throws Exception {
        final var randomizer = new GaussianRandomizer(new Random(SEED), 0.0, 1.0);
        for (var i = 0; i < 1000; i++) {
            final var spread = Math.pow(10.0, i % 6 - 6.0);
            final var positions = new ArrayList<NEDPosition>();
            final var latitude = Math.atan(randomizer.nextDouble());
            final var longitude = randomizer.nextDouble();
            for (var j = 0; j < 2 + i % 3; j++) {
                positions.add(new NEDPosition(latitude + spread * randomizer.nextDouble(),
                        longitude + spread * randomizer.nextDouble(), 100.0 * randomizer.nextDouble()));
            }
            final var averager = estimate(positions, method);

            assertNotNull(averager.getAccuracy3D());
            assertNotNull(averager.getHorizontalAccuracy());
            assertTrue(averager.getAccuracy3D().getCovarianceMatrix().equals(averager.getCovariance()));
            assertTrue(averager.getHorizontalAccuracy().getCovarianceMatrix()
                    .equals(averager.getCovariance().getSubmatrix(0, 0, 1, 1)));
        }
    }

    /**
     * The curvilinear covariance on the surface matches finite differences of geodesics.
     */
    @Test
    void getCurvilinearCovariance_whenOnTheSurface_matchesGeodesicFiniteDifferences() throws Exception {
        for (final var geodesic : List.of(Geodesic.WGS84, new Geodesic(6000000.0, 0.01))) {
            final var positions = REGION.stream()
                    .map(p -> new NEDPosition(p.getLatitude(), p.getLongitude(), 0.0)).toList();
            final var averager = PositionAverager.builder().positions(positions).geodesic(geodesic).build();
            averager.estimate();
            final var mean = averager.getAveragePosition();
            final var lat = mean.getLatitude();
            final var lon = mean.getLongitude();

            final var north = geodesic.destination(lat, lon, 0.0, 10.0);
            final var south = geodesic.destination(lat, lon, Math.PI, 10.0);
            final var east = geodesic.destination(lat, lon, Math.PI / 2.0, 10.0);
            final var west = geodesic.destination(lat, lon, -Math.PI / 2.0, 10.0);
            final var scale = new double[]{(north.getEndLatitude() - south.getEndLatitude()) / 20.0,
                    (east.getEndLongitude() - west.getEndLongitude()) / 20.0, -1.0};

            assertCurvilinear(averager, scale);
        }
    }

    /**
     * The curvilinear covariance at height matches finite differences through ECEF coordinates.
     */
    @Test
    void getCurvilinearCovariance_whenAtHeight_matchesEcefFiniteDifferences() throws Exception {
        final var positions = REGION.stream()
                .map(p -> new NEDPosition(p.getLatitude(), p.getLongitude(), 10000.0)).toList();
        final var averager = estimate(positions, PositionAveragingMethod.N_VECTOR);
        final var mean = averager.getAveragePosition();
        final var rotation = CoordinateTransformation.nedToEcefMatrix(mean.getLatitude(), mean.getLongitude());

        final var scale = new double[]{
                (displaced(mean, rotation, 0, 10.0).getLatitude()
                        - displaced(mean, rotation, 0, -10.0).getLatitude()) / 20.0,
                (displaced(mean, rotation, 1, 10.0).getLongitude()
                        - displaced(mean, rotation, 1, -10.0).getLongitude()) / 20.0,
                -1.0};

        assertCurvilinear(averager, scale);
    }

    /**
     * The longitude variance is undefined at a pole.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getCurvilinearCovariance_whenMeanIsAtAPole_throwsPositionAveragingException(
            final PositionAveragingMethod method) throws Exception {
        final var averager = estimate(List.of(degrees(80.0, 0.0, 0.0), degrees(80.0, 180.0, 0.0)), method);

        assertThrows(PositionAveragingException.class, averager::getCurvilinearCovariance);
    }

    /**
     * Rotating all longitudes leaves the covariance unchanged.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getCovariance_whenLongitudesAreRotated_returnsTheSame(final PositionAveragingMethod method)
            throws Exception {
        final var rotated = REGION.stream().map(position -> new NEDPosition(position.getLatitude(),
                position.getLongitude() + Math.toRadians(179.0), position.getHeight())).toList();

        final var expected = estimate(REGION, method).getCovariance();
        final var result = estimate(rotated, method).getCovariance();

        assertTrue(expected.equals(result, 1e-3));
    }

    /**
     * Without an estimation there are no covariances nor accuracies.
     */
    @Test
    void getCovariance_whenNotEstimated_returnsNull() throws Exception {
        final var averager = PositionAverager.builder().positions(REGION).build();
        final var matrix = new Matrix(1, 1);

        assertNull(averager.getCovariance());
        assertFalse(averager.getCovariance(matrix));
        assertNull(averager.getEcefCovariance());
        assertNull(averager.getAverageCovariance());
        assertNull(averager.getCurvilinearCovariance());
        assertNull(averager.getAccuracy3D());
        assertNull(averager.getHorizontalAccuracy());
        assertEquals(1, matrix.getRows());
    }

    /**
     * The covariance matrices held by the returned accuracies are copies.
     */
    @Test
    void getAccuracy3D_whenItsCovarianceIsModified_keepsTheValue() throws Exception {
        final var averager = estimate(REGION, PositionAveragingMethod.GEODESIC);
        final var expected = averager.getCovariance();

        averager.getAccuracy3D().getCovarianceMatrix().initialize(0.0);
        averager.getHorizontalAccuracy().getCovarianceMatrix().initialize(0.0);

        assertEquals(expected, averager.getCovariance());
    }

    /**
     * Returned covariances are copies, and a provided matrix is resized.
     */
    @Test
    void getCovariance_whenResultIsModified_keepsTheValue() throws Exception {
        final var averager = estimate(REGION, PositionAveragingMethod.GEODESIC);
        final var expected = averager.getCovariance();
        final var matrix = new Matrix(1, 1);

        averager.getCovariance().initialize(0.0);

        assertTrue(averager.getCovariance(matrix));
        assertEquals(expected, matrix);
        matrix.initialize(0.0);
        assertEquals(expected, averager.getCovariance());
    }

    /**
     * Without an estimation there are no values.
     */
    @Test
    void getPositionWithCovariance_whenNotEstimated_returnsNull() {
        final var averager = PositionAverager.builder().positions(REGION).build();

        assertNull(averager.getPositionWithCovariance());
        assertNull(averager.getPositionWithAverageCovariance());
    }

    /**
     * The value holds the average position, the covariance of the positions and the accuracies of the averager.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getPositionWithCovariance_whenEstimated_matchesGetters(final PositionAveragingMethod method)
            throws Exception {
        final var averager = estimate(REGION, method);

        final var result = averager.getPositionWithCovariance();

        assertAveragePosition(averager, result);
        assertEquals(averager.getCovariance(), result.getCovariance());
        assertEquals(averager.getCovariance(), result.getNedCovariance());
        assertTrue(averager.getEcefCovariance().equals(result.getEcefCovariance(), MATRIX_ERROR));

        final var accuracy3D = averager.getAccuracy3D();
        accuracy3D.setConfidence(CONFIDENCE);
        assertEquals(accuracy3D.getSmallestAccuracyMeters(),
                result.getAccuracy3D(CONFIDENCE).getSmallestAccuracyMeters(), POSITION_ERROR);
        assertEquals(accuracy3D.getLargestAccuracyMeters(),
                result.getAccuracy3D(CONFIDENCE).getLargestAccuracyMeters(), POSITION_ERROR);

        final var horizontalAccuracy = averager.getHorizontalAccuracy();
        horizontalAccuracy.setConfidence(CONFIDENCE);
        assertEquals(horizontalAccuracy.getSmallestAccuracyMeters(),
                result.getHorizontalAccuracy(CONFIDENCE).getSmallestAccuracyMeters(), POSITION_ERROR);
        assertEquals(horizontalAccuracy.getLargestAccuracyMeters(),
                result.getHorizontalAccuracy(CONFIDENCE).getLargestAccuracyMeters(), POSITION_ERROR);
    }

    /**
     * The value holds the average position and its covariance, which in ECEF axes is the one of the positions scaled by
     * the ratio of traces.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getPositionWithAverageCovariance_whenEstimated_matchesGetters(final PositionAveragingMethod method)
            throws Exception {
        final var averager = estimate(REGION, method);

        final var result = averager.getPositionWithAverageCovariance();

        assertAveragePosition(averager, result);
        assertEquals(averager.getAverageCovariance(), result.getCovariance());
        final var ratio = trace(averager.getAverageCovariance()) / trace(averager.getCovariance());
        assertTrue(averager.getEcefCovariance().multiplyByScalarAndReturnNew(ratio)
                .equals(result.getEcefCovariance(), MATRIX_ERROR));
    }

    /**
     * Both values keep the geodesic of the estimation, even if another one is set afterward.
     */
    @Test
    void getPositionWithCovariance_whenCustomGeodesic_keepsGeodesicOfEstimation() throws Exception {
        final var geodesic = new Geodesic(6000000.0, 0.01);
        final var averager = PositionAverager.builder().positions(REGION).geodesic(geodesic).build();
        averager.estimate();
        averager.setGeodesic(Geodesic.WGS84);

        assertSame(geodesic, averager.getPositionWithCovariance().getGeodesic());
        assertSame(geodesic, averager.getPositionWithAverageCovariance().getGeodesic());
    }

    /**
     * A single position gives values with that position and zero covariances.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getPositionWithCovariance_whenOnePosition_returnsZeroCovariances(final PositionAveragingMethod method)
            throws Exception {
        final var zero = new Matrix(DIMENSIONS, DIMENSIONS);
        final var averager = estimate(REGION.subList(0, 1), method);

        for (final var result : List.of(averager.getPositionWithCovariance(),
                averager.getPositionWithAverageCovariance())) {
            assertAveragePosition(averager, result);
            assertEquals(zero, result.getCovariance());
            assertEquals(zero, result.getEcefCovariance());
        }
    }

    /**
     * Values can be built from the covariances of a few positions, including singular ones.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getPositionWithCovariance_whenFewRandomPositions_acceptsCovariance(final PositionAveragingMethod method)
            throws Exception {
        final var randomizer = new GaussianRandomizer(new Random(SEED), 0.0, 1.0);
        for (var i = 0; i < 1000; i++) {
            final var spread = Math.pow(10.0, i % 6 - 6.0);
            final var positions = new ArrayList<NEDPosition>();
            final var latitude = Math.atan(randomizer.nextDouble());
            final var longitude = randomizer.nextDouble();
            for (var j = 0; j < 2 + i % 3; j++) {
                positions.add(new NEDPosition(latitude + spread * randomizer.nextDouble(),
                        longitude + spread * randomizer.nextDouble(), 100.0 * randomizer.nextDouble()));
            }
            final var averager = estimate(positions, method);

            assertNotNull(averager.getPositionWithCovariance());
            assertNotNull(averager.getPositionWithAverageCovariance());
        }
    }

    /**
     * An average position next to the center of the Earth has no NED axes, so no value can be built.
     */
    @Test
    void getPositionWithCovariance_whenMeanIsNearEarthCenter_throwsIllegalArgumentException() throws Exception {
        final var averager = estimate(List.of(new NEDPosition(0.0, 0.0, HEIGHT_NEAR_EARTH_CENTER)),
                PositionAveragingMethod.GEODESIC);

        assertThrows(IllegalArgumentException.class, averager::getPositionWithCovariance);
        assertThrows(IllegalArgumentException.class, averager::getPositionWithAverageCovariance);
    }

    /**
     * Two positions a few ulps apart, with very different weights, give finite results. The inverse geodesic problem
     * used to return NaN for them.
     *
     * @param method averaging method.
     * @throws Exception if the estimation fails.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void getCovariance_whenPositionsAreAlmostCoincident_returnsFiniteValues(final PositionAveragingMethod method)
            throws Exception {
        final var averager = PositionAverager.builder()
                .positions(List.of(new NEDPosition(0.8786074963029753, 2.7561510123868707, 100.0),
                        new NEDPosition(0.8786074808934564, 2.756151134942173, 100.0)))
                .weights(new double[]{1e5, 1e-3})
                .method(method)
                .build();
        averager.estimate();

        for (final var element : averager.getCovariance().getBuffer()) {
            assertTrue(Double.isFinite(element));
        }
        assertTrue(Double.isFinite(averager.getMaxDistance()));
        assertNotNull(averager.getPositionWithCovariance());
        assertNotNull(averager.getPositionWithAverageCovariance());
    }

    /**
     * Checks the curvilinear covariance against the provided diagonal scale.
     *
     * @param averager estimated averager.
     * @param scale    expected diagonal of the transformation.
     * @throws PositionAveragingException if the mean is at a pole.
     */
    private static void assertCurvilinear(final PositionAverager averager, final double[] scale)
            throws PositionAveragingException {
        final var covariance = averager.getCovariance();

        final var result = averager.getCurvilinearCovariance();

        for (var row = 0; row < DIMENSIONS; row++) {
            for (var column = 0; column < DIMENSIONS; column++) {
                final var expected = scale[row] * scale[column] * covariance.getElementAt(row, column);
                assertEquals(expected, result.getElementAt(row, column), 1e-6 * Math.abs(expected));
            }
        }
        assertSymmetric(result);
    }

    /**
     * Checks that a value holds the average position of an averager.
     *
     * @param averager estimated averager.
     * @param value    value returned by the averager.
     */
    private static void assertAveragePosition(final PositionAverager averager, final PositionWithCovariance value) {
        assertEquals(FrameType.LOCAL_NAVIGATION_FRAME, value.getFrameType());
        assertEquals(averager.getAveragePosition(), value.getNedPosition());
        assertTrue(averager.getAverageEcefPosition().equals(value.getEcefPosition(), POSITION_ERROR));
    }

    /**
     * Displaces a position along one of its NED axes.
     *
     * @param position position.
     * @param rotation NED to ECEF rotation at the position.
     * @param axis     index of the axis.
     * @param distance distance in meters.
     * @return the displaced position.
     */
    private static NEDPosition displaced(final NEDPosition position, final Matrix rotation, final int axis,
                                         final double distance) {
        final var ecef = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecef);
        final var result = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(ecef.getX() + distance * rotation.getElementAt(0, axis),
                ecef.getY() + distance * rotation.getElementAt(1, axis),
                ecef.getZ() + distance * rotation.getElementAt(2, axis), result);
        return result;
    }

    /**
     * Checks that a matrix is exactly symmetric.
     *
     * @param matrix matrix.
     */
    private static void assertSymmetric(final Matrix matrix) {
        assertEquals(matrix.transposeAndReturnNew(), matrix);
    }

    /**
     * Computes the trace of a covariance.
     *
     * @param matrix covariance.
     * @return its trace.
     */
    private static double trace(final Matrix matrix) {
        return matrix.getElementAt(0, 0) + matrix.getElementAt(1, 1) + matrix.getElementAt(2, 2);
    }

    /**
     * Creates and estimates an averager.
     *
     * @param positions positions to be averaged.
     * @param method    averaging method.
     * @return the estimated averager.
     * @throws Exception if the estimation fails.
     */
    private static PositionAverager estimate(final List<NEDPosition> positions,
                                             final PositionAveragingMethod method) throws Exception {
        final var averager = PositionAverager.builder().positions(positions).method(method).build();
        averager.estimate();
        return averager;
    }

    /**
     * Draws positions with the known NED covariance around a center.
     *
     * @param center center of the positions.
     * @return the positions.
     */
    private static List<NEDPosition> samples(final NEDPosition center) {
        final var randomizer = new GaussianRandomizer(new Random(SEED), 0.0, 1.0);
        final var result = new ArrayList<NEDPosition>(SAMPLES);
        for (var i = 0; i < SAMPLES; i++) {
            final var first = randomizer.nextDouble();
            final var second = randomizer.nextDouble();
            final var north = SIGMA_NORTH * first;
            final var east = SIGMA_EAST * (CORRELATION * first
                    + Math.sqrt(1.0 - CORRELATION * CORRELATION) * second);
            final var down = SIGMA_DOWN * randomizer.nextDouble();
            final var data = Geodesic.WGS84.destination(center.getLatitude(), center.getLongitude(),
                    Math.atan2(east, north), Math.hypot(north, east));
            result.add(new NEDPosition(data.getEndLatitude(), data.getEndLongitude(), center.getHeight() - down));
        }
        return result;
    }

    /**
     * Creates a position from angles in degrees.
     *
     * @param latitude  latitude in degrees.
     * @param longitude longitude in degrees.
     * @param height    height in meters.
     * @return the position.
     */
    private static NEDPosition degrees(final double latitude, final double longitude, final double height) {
        return new NEDPosition(Math.toRadians(latitude), Math.toRadians(longitude), height);
    }
}
