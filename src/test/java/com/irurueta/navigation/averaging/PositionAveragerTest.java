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

import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import com.irurueta.units.DistanceUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PositionAverager}.
 */
class PositionAveragerTest {

    /**
     * Seed of random generators.
     */
    private static final long SEED = 48L;

    /**
     * Tolerance for angles, expressed in radians.
     */
    private static final double ANGLE_ERROR = 1e-9;

    /**
     * Tolerance for lengths, expressed in meters.
     */
    private static final double LENGTH_ERROR = 1e-6;

    /**
     * Mean radius of the Earth, in meters.
     */
    private static final double EARTH_RADIUS = 6371000.0;

    /**
     * Number of positions of a cluster.
     */
    private static final int CLUSTER_SIZE = 2000;

    /**
     * Height of clustered positions.
     */
    private static final double CLUSTER_HEIGHT = 100.0;

    /**
     * Positions thousands of kilometers apart: Barcelona, New York, Tokyo, Cairo and Sao Paulo.
     */
    private static final List<NEDPosition> CITIES = List.of(
            degrees(41.39, 2.17, 12.0), degrees(40.71, -74.01, 10.0), degrees(35.68, 139.69, 40.0),
            degrees(30.04, 31.24, 23.0), degrees(-23.55, -46.63, 760.0));

    /**
     * Positions hundreds of kilometers apart.
     */
    private static final List<NEDPosition> REGION = List.of(
            degrees(41.39, 2.17, 12.0), degrees(40.42, -3.70, 650.0), degrees(43.60, 1.44, 150.0),
            degrees(39.47, -0.38, 15.0));

    /**
     * A newly created instance has default settings and no results.
     */
    @Test
    void constructor_whenCalled_setsDefaultsAndNoResults() {
        final var averager = new PositionAverager();

        assertFalse(averager.isReady());
        assertNull(averager.getPositions());
        assertNull(averager.getWeights());
        assertEquals(PositionAveragingMethod.GEODESIC, averager.getMethod());
        assertEquals(Geodesic.WGS84, averager.getGeodesic());
        assertEquals(1e-6, averager.getTolerance());
        assertEquals(100, averager.getMaxIterations());
        assertTrue(averager.isUnbiasedCovariance());
        assertNoResults(averager);
    }

    /**
     * Valid settings are stored.
     */
    @Test
    void setMethod_whenValid_getMethodReturnsIt() {
        final var averager = new PositionAverager();
        final var geodesic = new Geodesic(EARTH_RADIUS, 0.0);

        averager.setMethod(PositionAveragingMethod.ECEF);
        averager.setGeodesic(geodesic);
        averager.setTolerance(0.5);
        averager.setMaxIterations(3);
        averager.setUnbiasedCovariance(false);

        assertEquals(PositionAveragingMethod.ECEF, averager.getMethod());
        assertEquals(geodesic, averager.getGeodesic());
        assertEquals(0.5, averager.getTolerance());
        assertEquals(3, averager.getMaxIterations());
        assertFalse(averager.isUnbiasedCovariance());
    }

    /**
     * Null method and geodesic are rejected.
     */
    @Test
    void setMethod_whenNull_throwsIllegalArgumentException() {
        final var averager = new PositionAverager();

        assertThrows(IllegalArgumentException.class, () -> averager.setMethod(null));
        assertThrows(IllegalArgumentException.class, () -> averager.setGeodesic(null));
    }

    /**
     * Tolerance must be finite and positive.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY})
    void setTolerance_whenInvalid_throwsIllegalArgumentException(final double tolerance) {
        final var averager = new PositionAverager();

        assertThrows(IllegalArgumentException.class, () -> averager.setTolerance(tolerance));
    }

    /**
     * Maximum iterations must be positive.
     */
    @Test
    void setMaxIterations_whenNotPositive_throwsIllegalArgumentException() {
        final var averager = new PositionAverager();

        assertThrows(IllegalArgumentException.class, () -> averager.setMaxIterations(0));
    }

    /**
     * Invalid positions are rejected.
     */
    @Test
    void setPositions_whenInvalid_throwsIllegalArgumentException() {
        final var averager = new PositionAverager();
        final var invalid = new ArrayList<List<NEDPosition>>();
        invalid.add(null);
        invalid.add(List.of());
        invalid.add(Arrays.asList(new NEDPosition(), null));
        invalid.add(List.of(new NEDPosition(Double.NaN, 0.0, 0.0)));
        invalid.add(List.of(new NEDPosition(0.0, Double.POSITIVE_INFINITY, 0.0)));
        invalid.add(List.of(new NEDPosition(0.0, 0.0, Double.NaN)));
        invalid.add(List.of(new NEDPosition(1.6, 0.0, 0.0)));
        invalid.add(List.of(new NEDPosition(-1.6, 0.0, 0.0)));

        for (final var positions : invalid) {
            assertThrows(IllegalArgumentException.class, () -> averager.setPositions(positions));
        }
        assertFalse(averager.isReady());
    }

    /**
     * Positions are copied when set and when read.
     */
    @Test
    void setPositions_whenInputIsModified_keepsCopies() {
        final var position = new NEDPosition(0.5, 0.25, 10.0);
        final var expected = new NEDPosition(position);
        final var averager = new PositionAverager();
        averager.setPositions(List.of(position));

        position.setHeight(20.0);
        averager.getPositions().getFirst().setHeight(30.0);

        assertTrue(averager.isReady());
        assertEquals(expected, averager.getPositions().getFirst());
        assertNotSame(averager.getPositions().getFirst(), averager.getPositions().getFirst());
    }

    /**
     * Invalid ECEF positions are rejected.
     */
    @Test
    void setEcefPositions_whenInvalid_throwsIllegalArgumentException() {
        final var averager = new PositionAverager();
        final var invalid = new ArrayList<List<ECEFPosition>>();
        invalid.add(null);
        invalid.add(List.of());
        invalid.add(Arrays.asList(new ECEFPosition(EARTH_RADIUS, 0.0, 0.0), null));
        invalid.add(List.of(new ECEFPosition(0.0, 0.0, 0.0)));
        invalid.add(List.of(new ECEFPosition(42000.0, 0.0, 0.0)));
        invalid.add(List.of(new ECEFPosition(Double.NaN, 0.0, 0.0)));
        invalid.add(List.of(new ECEFPosition(Double.POSITIVE_INFINITY, 0.0, 0.0)));

        for (final var positions : invalid) {
            assertThrows(IllegalArgumentException.class, () -> averager.setEcefPositions(positions));
        }
        assertFalse(averager.isReady());
    }

    /**
     * ECEF positions are converted into curvilinear ones.
     */
    @Test
    void setEcefPositions_whenValid_convertsThem() {
        final var averager = new PositionAverager();

        averager.setEcefPositions(CITIES.stream().map(PositionAveragerTest::toEcef).toList());

        final var result = averager.getPositions();
        for (var i = 0; i < CITIES.size(); i++) {
            assertTrue(CITIES.get(i).equals(result.get(i), 1e-7));
        }
    }

    /**
     * Invalid weights are rejected.
     */
    @Test
    void setWeights_whenInvalid_throwsIllegalArgumentException() {
        final var averager = new PositionAverager();
        final var invalid = List.of(new double[0], new double[]{1.0, -1.0}, new double[]{Double.NaN},
                new double[]{Double.POSITIVE_INFINITY}, new double[]{0.0, 0.0},
                new double[]{Double.MAX_VALUE, Double.MAX_VALUE});

        for (final var weights : invalid) {
            assertThrows(IllegalArgumentException.class, () -> averager.setWeights(weights));
        }
        assertNull(averager.getWeights());
    }

    /**
     * Weights are copied when set and when read, and can be removed.
     */
    @Test
    void setWeights_whenValid_keepsCopies() {
        final var weights = new double[]{1.0, 2.0};
        final var averager = new PositionAverager();
        averager.setWeights(weights);

        weights[0] = 3.0;
        averager.getWeights()[1] = 4.0;

        assertArrayEquals(new double[]{1.0, 2.0}, averager.getWeights());
        averager.setWeights(null);
        assertNull(averager.getWeights());
    }

    /**
     * Positions and weights cannot have different lengths.
     */
    @Test
    void setWeights_whenLengthsDiffer_throwsIllegalArgumentException() {
        final var averager = new PositionAverager();
        averager.setPositions(REGION);
        assertThrows(IllegalArgumentException.class, () -> averager.setWeights(new double[]{1.0}));

        averager.setWeights(new double[]{1.0, 2.0, 3.0, 4.0});
        assertThrows(IllegalArgumentException.class, () -> averager.setPositions(CITIES));
        assertEquals(REGION, averager.getPositions());
    }

    /**
     * Positions matching the length of weights set before them are accepted.
     */
    @Test
    void setPositions_whenLengthMatchesWeights_storesThem() {
        final var averager = new PositionAverager();
        averager.setWeights(new double[]{1.0, 2.0, 3.0, 4.0});

        averager.setPositions(REGION);

        assertEquals(REGION, averager.getPositions());
    }

    /**
     * Estimating without positions fails.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        final var averager = new PositionAverager();

        assertThrows(NotReadyException.class, averager::estimate);
    }

    /**
     * For clusters the methods agree horizontally and only the ECEF one sinks.
     */
    @ParameterizedTest
    @ValueSource(doubles = {10.0, 100.0, 1000.0})
    void estimate_whenPositionsAreClustered_methodsAgree(final double sigma) throws Exception {
        final var positions = cluster(sigma);
        final var ecef = estimate(positions, PositionAveragingMethod.ECEF);
        final var nVector = estimate(positions, PositionAveragingMethod.N_VECTOR);
        final var geodesic = estimate(positions, PositionAveragingMethod.GEODESIC);

        final var expected = geodesic.getAveragePosition();
        assertTrue(horizontalDistance(expected, ecef.getAveragePosition()) < 0.01);
        assertTrue(horizontalDistance(expected, nVector.getAveragePosition()) < 0.01);
        assertEquals(CLUSTER_HEIGHT, expected.getHeight(), LENGTH_ERROR);
        assertEquals(CLUSTER_HEIGHT, nVector.getAveragePosition().getHeight(), LENGTH_ERROR);

        geodesic.setUnbiasedCovariance(false);
        geodesic.estimate();
        final var covariance = geodesic.getCovariance();
        final var bias = -(covariance.getElementAt(0, 0) + covariance.getElementAt(1, 1)) / (2.0 * EARTH_RADIUS);
        final var height = ecef.getAveragePosition().getHeight();
        if (sigma >= 1000.0) {
            assertEquals(bias, height - CLUSTER_HEIGHT, 0.01 * Math.abs(bias));
        } else {
            assertEquals(CLUSTER_HEIGHT + bias, height, LENGTH_ERROR + 0.01 * Math.abs(bias));
        }
    }

    /**
     * Positions on both sides of the antimeridian are averaged on it.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenAcrossAntimeridian_returnsMeanOnIt(final PositionAveragingMethod method) throws Exception {
        final var result = estimate(List.of(degrees(10.0, 179.0, 0.0), degrees(10.0, -179.0, 0.0)), method)
                .getAveragePosition();

        assertEquals(Math.PI, Math.abs(result.getLongitude()), ANGLE_ERROR);
        assertEquals(10.0, Math.toDegrees(result.getLatitude()), 0.01);
    }

    /**
     * Positions around a pole are averaged at the pole.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenAroundAPole_returnsThePole(final PositionAveragingMethod method) throws Exception {
        for (final var sign : new double[]{1.0, -1.0}) {
            final var result = estimate(List.of(degrees(sign * 80.0, 0.0, 0.0), degrees(sign * 80.0, 180.0, 0.0)),
                    method).getAveragePosition();

            assertEquals(sign * Math.PI / 2.0, result.getLatitude(), ANGLE_ERROR);
        }
    }

    /**
     * Surface methods return the mean height across the antimeridian and around a pole.
     */
    @ParameterizedTest
    @EnumSource(value = PositionAveragingMethod.class, names = {"N_VECTOR", "GEODESIC"})
    void estimate_whenSurfaceMethodAcrossSingularities_keepsMeanHeight(final PositionAveragingMethod method)
            throws Exception {
        final var meridian = estimate(List.of(degrees(10.0, 179.0, 100.0), degrees(10.0, -179.0, 300.0)), method);
        final var pole = estimate(List.of(degrees(80.0, 0.0, 100.0), degrees(80.0, 180.0, 300.0)), method);

        assertEquals(Math.PI, Math.abs(meridian.getAveragePosition().getLongitude()), ANGLE_ERROR);
        assertEquals(200.0, meridian.getAveragePosition().getHeight(), LENGTH_ERROR);
        assertEquals(Math.PI / 2.0, pole.getAveragePosition().getLatitude(), ANGLE_ERROR);
        assertEquals(200.0, pole.getAveragePosition().getHeight(), LENGTH_ERROR);
    }

    /**
     * With positions far apart, surface methods keep the mean height while the ECEF one sinks.
     */
    @Test
    void estimate_whenPositionsAreFarApart_surfaceMethodsKeepMeanHeight() throws Exception {
        final var meanHeight = CITIES.stream().mapToDouble(NEDPosition::getHeight).average().orElseThrow();

        final var geodesic = estimate(CITIES, PositionAveragingMethod.GEODESIC);
        final var nVector = estimate(CITIES, PositionAveragingMethod.N_VECTOR);
        final var ecef = estimate(CITIES, PositionAveragingMethod.ECEF);

        assertEquals(meanHeight, geodesic.getAveragePosition().getHeight(), LENGTH_ERROR);
        assertEquals(meanHeight, nVector.getAveragePosition().getHeight(), LENGTH_ERROR);
        assertTrue(ecef.getAveragePosition().getHeight() < -1000000.0);
        assertTrue(geodesic.getIterations() > 1);
        assertEquals(0, nVector.getIterations());
        assertEquals(0, ecef.getIterations());
        for (final var averager : List.of(geodesic, nVector, ecef)) {
            assertTrue(averager.getMeanResultantLength() > 0.0);
            assertTrue(averager.getMeanResultantLength() < 1.0);
            final var mean = averager.getAveragePosition();
            final var expected = CITIES.stream().mapToDouble(city -> horizontalDistance(mean, city)).max()
                    .orElseThrow();
            assertEquals(expected, averager.getMaxDistance(), LENGTH_ERROR);
            assertEquals(expected, averager.getMaxDistanceAsDistance().getValue().doubleValue(), LENGTH_ERROR);
            assertEquals(DistanceUnit.METER, averager.getMaxDistanceAsDistance().getUnit());
        }
    }

    /**
     * The geodesic mean minimizes the weighted sum of squared distances.
     */
    @Test
    void estimate_whenGeodesic_returnsLocalMinimumOfSquaredDistances() throws Exception {
        final var weights = new double[]{1.0, 2.0, 3.0, 0.5};
        final var averager = PositionAverager.builder().positions(REGION).weights(weights).build();

        averager.estimate();

        final var mean = averager.getAveragePosition();
        final var cost = cost(mean, REGION, weights);
        for (var i = 0; i < 4; i++) {
            final var data = Geodesic.WGS84.destination(mean.getLatitude(), mean.getLongitude(), i * Math.PI / 2.0,
                    10.0);
            final var displaced = new NEDPosition(data.getEndLatitude(), data.getEndLongitude(), 0.0);
            assertTrue(cost(displaced, REGION, weights) > cost);
        }
        var north = 0.0;
        var east = 0.0;
        for (var i = 0; i < weights.length; i++) {
            final var data = Geodesic.WGS84.inverse(mean, REGION.get(i));
            north += weights[i] * data.getDistanceMeters() * Math.cos(data.getInitialAzimuth());
            east += weights[i] * data.getDistanceMeters() * Math.sin(data.getInitialAzimuth());
        }
        assertTrue(Math.hypot(north, east) / Arrays.stream(weights).sum() < averager.getTolerance());
    }

    /**
     * The geodesic mean of two positions is the midpoint of the geodesic joining them, on any ellipsoid.
     */
    @Test
    void estimate_whenTwoPositions_returnsGeodesicMidpoint() throws Exception {
        for (final var geodesic : List.of(Geodesic.WGS84, new Geodesic(EARTH_RADIUS, 0.0))) {
            final var first = CITIES.get(0);
            final var second = CITIES.get(1);
            final var averager = PositionAverager.builder().positions(List.of(first, second)).geodesic(geodesic)
                    .build();

            averager.estimate();

            final var inverse = geodesic.inverse(first, second);
            final var data = geodesic.destination(first.getLatitude(), first.getLongitude(),
                    inverse.getInitialAzimuth(), inverse.getDistanceMeters() / 2.0);
            final var expected = new NEDPosition(data.getEndLatitude(), data.getEndLongitude(), 0.0);
            assertTrue(geodesic.inverse(expected, averager.getAveragePosition()).getDistanceMeters() < 1e-5);
        }
    }

    /**
     * Unit weights are the same as no weights.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenWeightsAreUnit_matchesNoWeights(final PositionAveragingMethod method) throws Exception {
        final var expected = estimate(REGION, method);
        final var averager = estimate(REGION, method);
        averager.setWeights(new double[]{1.0, 1.0, 1.0, 1.0});

        averager.estimate();

        assertEquals(expected.getAveragePosition(), averager.getAveragePosition());
        assertEquals(expected.getCovariance(), averager.getCovariance());
    }

    /**
     * Integer weights are the same as repeating positions.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenWeightsAreIntegers_matchesRepeatedPositions(final PositionAveragingMethod method)
            throws Exception {
        final var repeated = new ArrayList<NEDPosition>();
        repeated.add(REGION.get(0));
        repeated.add(REGION.get(0));
        repeated.add(REGION.get(1));
        repeated.add(REGION.get(2));
        repeated.add(REGION.get(2));
        repeated.add(REGION.get(2));
        final var expected = estimate(repeated, method);
        final var averager = PositionAverager.builder().positions(REGION.subList(0, 3))
                .weights(new double[]{2.0, 1.0, 3.0}).method(method).build();

        averager.estimate();

        assertSamePosition(expected.getAveragePosition(), averager.getAveragePosition());
        assertEquals(expected.getMeanResultantLength(), averager.getMeanResultantLength(), 1e-12);
    }

    /**
     * Positions of zero weight are ignored.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenWeightIsZero_matchesRemovedPosition(final PositionAveragingMethod method) throws Exception {
        final var positions = new ArrayList<>(REGION);
        positions.add(CITIES.get(2));
        final var expected = estimate(REGION, method);
        final var averager = PositionAverager.builder().positions(positions)
                .weights(new double[]{1.0, 1.0, 1.0, 1.0, 0.0}).method(method).build();

        averager.estimate();

        assertSamePosition(expected.getAveragePosition(), averager.getAveragePosition());
        assertEquals(expected.getMaxDistance(), averager.getMaxDistance(), LENGTH_ERROR);
        assertTrue(expected.getCovariance().equals(averager.getCovariance(), 1e-3));
    }

    /**
     * Rotating all longitudes only rotates the mean longitude.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenLongitudesAreRotated_rotatesMeanLongitude(final PositionAveragingMethod method)
            throws Exception {
        final var rotation = Math.toRadians(179.0);
        final var rotated = REGION.stream().map(position -> new NEDPosition(position.getLatitude(),
                position.getLongitude() + rotation, position.getHeight())).toList();

        final var expected = estimate(REGION, method).getAveragePosition();
        final var result = estimate(rotated, method).getAveragePosition();

        assertEquals(expected.getLatitude(), result.getLatitude(), ANGLE_ERROR);
        assertEquals(expected.getHeight(), result.getHeight(), LENGTH_ERROR);
        assertEquals(0.0, Math.IEEEremainder(result.getLongitude() - expected.getLongitude() - rotation,
                2.0 * Math.PI), ANGLE_ERROR);
    }

    /**
     * The mean of antipodal positions is undefined.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenAntipodal_throwsPositionAveragingException(final PositionAveragingMethod method) {
        for (final var positions : List.of(List.of(degrees(0.0, 0.0, 0.0), degrees(0.0, 180.0, 0.0)),
                List.of(degrees(30.0, 20.0, 0.0), degrees(-30.0, -160.0, 0.0)))) {
            final var averager = PositionAverager.builder().positions(positions).method(method).build();

            assertThrows(PositionAveragingException.class, averager::estimate);
            assertNoResults(averager);
        }
    }

    /**
     * A centroid at the center of the Earth is rejected, even if conversions return finite values there.
     */
    @Test
    void estimate_whenEcefCentroidIsAtTheCenter_throwsPositionAveragingException() {
        final var radius = Geodesic.WGS84.getMajorRadius();
        final var averager = PositionAverager.builder()
                .ecefPositions(List.of(new ECEFPosition(radius, 0.0, 0.0), new ECEFPosition(-radius, 0.0, 0.0)))
                .method(PositionAveragingMethod.ECEF).build();

        assertThrows(PositionAveragingException.class, averager::estimate);
        assertNoResults(averager);
    }

    /**
     * A centroid that cannot be converted to finite coordinates is rejected.
     */
    @Test
    void estimate_whenEcefCentroidConversionIsNotFinite_throwsPositionAveragingException() {
        final var averager = PositionAverager.builder()
                .positions(List.of(new NEDPosition(0.0, 0.0, 1e300), new NEDPosition(0.0, 0.1, 1e300)))
                .method(PositionAveragingMethod.ECEF).build();

        assertThrows(PositionAveragingException.class, averager::estimate);
    }

    /**
     * The mean of positions evenly spread around the Earth is undefined.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenEvenlySpread_throwsPositionAveragingException(final PositionAveragingMethod method) {
        final var averager = PositionAverager.builder()
                .positions(List.of(degrees(0.0, 0.0, 0.0), degrees(0.0, 120.0, 0.0), degrees(0.0, -120.0, 0.0)))
                .method(method).build();

        assertThrows(PositionAveragingException.class, averager::estimate);
    }

    /**
     * A failure after a success leaves no results.
     */
    @Test
    void estimate_whenItDoesNotConverge_throwsAndLeavesNoResults() throws Exception {
        final var averager = estimate(CITIES, PositionAveragingMethod.GEODESIC);
        averager.setMaxIterations(1);
        assertTrue(averager.getIterations() > 1);

        assertThrows(PositionAveragingException.class, averager::estimate);

        assertNoResults(averager);
    }

    /**
     * With a single effective position, the mean is an exact copy of it.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void estimate_whenOneEffectivePosition_returnsIt(final PositionAveragingMethod method) throws Exception {
        final var position = new NEDPosition(0.5, 3.0, 10.0);
        final var single = estimate(List.of(position), method);
        final var weighted = PositionAverager.builder()
                .positions(List.of(CITIES.get(0), position, CITIES.get(1)))
                .weights(new double[]{0.0, 2.0, 0.0}).method(method).build();
        weighted.estimate();

        for (final var averager : List.of(single, weighted)) {
            assertEquals(position, averager.getAveragePosition());
            assertEquals(toEcef(position), averager.getAverageEcefPosition());
            assertEquals(1.0, averager.getMeanResultantLength());
            assertEquals(0.0, averager.getMaxDistance());
            assertEquals(0, averager.getIterations());
        }
    }

    /**
     * Result getters with arguments fill them only when results are available.
     */
    @Test
    void getAveragePosition_whenResultIsProvided_fillsItOnlyIfAvailable() throws Exception {
        final var averager = PositionAverager.builder().positions(REGION).build();
        final var position = new NEDPosition();
        final var ecefPosition = new ECEFPosition();
        assertFalse(averager.getAveragePosition(position));
        assertFalse(averager.getAverageEcefPosition(ecefPosition));

        averager.estimate();

        assertTrue(averager.getAveragePosition(position));
        assertTrue(averager.getAverageEcefPosition(ecefPosition));
        assertEquals(averager.getAveragePosition(), position);
        assertEquals(averager.getAverageEcefPosition(), ecefPosition);
        assertEquals(toEcef(position), ecefPosition);
        assertNotSame(averager.getAveragePosition(), averager.getAveragePosition());
        assertNotSame(averager.getAverageEcefPosition(), averager.getAverageEcefPosition());
    }

    /**
     * Checks that there are no results.
     *
     * @param averager instance to be checked.
     */
    private static void assertNoResults(final PositionAverager averager) {
        assertNull(averager.getAveragePosition());
        assertNull(averager.getAverageEcefPosition());
        assertNull(averager.getMaxDistanceAsDistance());
        assertTrue(Double.isNaN(averager.getMaxDistance()));
        assertTrue(Double.isNaN(averager.getMeanResultantLength()));
        assertEquals(0, averager.getIterations());
    }

    /**
     * Checks that two positions are equal up to numerical errors.
     *
     * @param expected expected position.
     * @param actual   actual position.
     */
    private static void assertSamePosition(final NEDPosition expected, final NEDPosition actual) {
        assertEquals(expected.getLatitude(), actual.getLatitude(), ANGLE_ERROR);
        assertEquals(expected.getLongitude(), actual.getLongitude(), ANGLE_ERROR);
        assertEquals(expected.getHeight(), actual.getHeight(), LENGTH_ERROR);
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
     * Creates Gaussian positions around a point.
     *
     * @param sigma north and east standard deviations in meters.
     * @return the positions.
     */
    private static List<NEDPosition> cluster(final double sigma) {
        final var randomizer = new GaussianRandomizer(new Random(SEED), 0.0, sigma);
        final var uniform = new UniformRandomizer(new Random(SEED));
        final var center = degrees(41.4 + uniform.nextDouble(-0.01, 0.01), 2.2, 0.0);
        final var result = new ArrayList<NEDPosition>(CLUSTER_SIZE);
        for (var i = 0; i < CLUSTER_SIZE; i++) {
            final var north = randomizer.nextDouble();
            final var east = randomizer.nextDouble();
            final var data = Geodesic.WGS84.destination(center.getLatitude(), center.getLongitude(),
                    Math.atan2(east, north), Math.hypot(north, east));
            result.add(new NEDPosition(data.getEndLatitude(), data.getEndLongitude(), CLUSTER_HEIGHT));
        }
        return result;
    }

    /**
     * Computes the weighted sum of squared geodesic distances.
     *
     * @param mean      point from which distances are measured.
     * @param positions positions.
     * @param weights   weights of the positions.
     * @return the sum.
     */
    private static double cost(final NEDPosition mean, final List<NEDPosition> positions, final double[] weights) {
        var result = 0.0;
        for (var i = 0; i < weights.length; i++) {
            final var distance = horizontalDistance(mean, positions.get(i));
            result += weights[i] * distance * distance;
        }
        return result;
    }

    /**
     * Computes the geodesic distance between two positions.
     *
     * @param first  first position.
     * @param second second position.
     * @return distance in meters.
     */
    private static double horizontalDistance(final NEDPosition first, final NEDPosition second) {
        return Geodesic.WGS84.inverse(first, second).getDistanceMeters();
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

    /**
     * Converts a position to ECEF coordinates.
     *
     * @param position position.
     * @return ECEF position.
     */
    private static ECEFPosition toEcef(final NEDPosition position) {
        final var result = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, result);
        return result;
    }
}
