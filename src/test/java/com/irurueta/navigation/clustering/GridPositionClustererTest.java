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
package com.irurueta.navigation.clustering;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.averaging.PositionAccumulator;
import com.irurueta.navigation.averaging.PositionAverager;
import com.irurueta.navigation.averaging.PositionAveragingException;
import com.irurueta.navigation.averaging.PositionAveragingMethod;
import com.irurueta.navigation.averaging.WeightedPosition;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.statistics.InvalidCovarianceMatrixException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.Iterator;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of {@link GridPositionClusterer}.
 */
class GridPositionClustererTest {

    /**
     * Side of the cells used in most tests, in meters.
     */
    private static final double CELL_SIZE = 50.0;

    /**
     * Minimum count used in most tests.
     */
    private static final double MIN_COUNT = 20.0;

    /**
     * Tolerance of the one-pass mean, in meters.
     */
    private static final double MEAN_TOLERANCE = 3e-6;

    /**
     * Tolerance of the one-pass mean next to the poles, in meters, where it is limited by the accuracy of the
     * conversion of the centroid from ECEF coordinates, as documented in that converter.
     */
    private static final double POLAR_MEAN_TOLERANCE = 0.15;

    /**
     * Relative tolerance of the one-pass horizontal covariance.
     */
    private static final double COVARIANCE_TOLERANCE = 1e-4;

    /**
     * Relative tolerance of values differing only by rounding errors.
     */
    private static final double ROUNDING_TOLERANCE = 1e-9;

    @Test
    void constructor_whenNoArguments_setsDefaults() {
        final var clusterer = new GridPositionClusterer();

        assertEquals(GridPositionClusterer.DEFAULT_CELL_SIZE, clusterer.getCellSize());
        assertEquals(GridPositionClusterer.DEFAULT_MIN_COUNT, clusterer.getMinCount());
        assertEquals(Integer.MAX_VALUE, clusterer.getMaxCells());
        assertTrue(clusterer.isUnbiasedCovariance());
        assertFalse(clusterer.isExactRefinement());
        assertEquals(PositionAveragingMethod.GEODESIC, clusterer.getRefinementMethod());
        assertEquals(0, clusterer.getCellCount());
    }

    @Test
    void build_whenValuesProvided_setsThem() {
        final var builder = GridPositionClusterer.builder()
                .refinementMethod(PositionAveragingMethod.ECEF)
                .exactRefinement(true)
                .unbiasedCovariance(false)
                .maxCells(7)
                .minCount(3.0)
                .cellSize(5.0);

        final var clusterer = builder.build();

        assertEquals(5.0, clusterer.getCellSize());
        assertEquals(3.0, clusterer.getMinCount());
        assertEquals(7, clusterer.getMaxCells());
        assertFalse(clusterer.isUnbiasedCovariance());
        assertTrue(clusterer.isExactRefinement());
        assertEquals(PositionAveragingMethod.ECEF, clusterer.getRefinementMethod());
        assertTrue(clusterer != builder.build());
    }

    @Test
    void build_whenNoValuesProvided_keepsDefaults() {
        assertEquals(GridPositionClusterer.DEFAULT_CELL_SIZE, GridPositionClusterer.builder().build().getCellSize());
    }

    @ParameterizedTest
    @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY})
    void setCellSize_whenNotFiniteAndPositive_throwsIllegalArgumentException(final double value) {
        final var clusterer = new GridPositionClusterer();

        assertThrows(IllegalArgumentException.class, () -> clusterer.setCellSize(value));
        final var builder = GridPositionClusterer.builder().cellSize(value);
        assertThrows(IllegalArgumentException.class, builder::build);
    }

    @Test
    void setCellSize_whenPositionsAccumulated_throwsIllegalStateException() throws PositionClusteringException {
        final var clusterer = new GridPositionClusterer();
        clusterer.add(ClusterTestData.degrees(41.4, 2.2, 100.0));

        assertThrows(IllegalStateException.class, () -> clusterer.setCellSize(1.0));

        clusterer.reset();
        clusterer.setCellSize(1.0);
        assertEquals(1.0, clusterer.getCellSize());
    }

    @ParameterizedTest
    @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY})
    void setMinCount_whenNotFiniteAndPositive_throwsIllegalArgumentException(final double value) {
        final var clusterer = new GridPositionClusterer();

        assertThrows(IllegalArgumentException.class, () -> clusterer.setMinCount(value));
    }

    @ParameterizedTest
    @ValueSource(ints = {0, -1})
    void setMaxCells_whenNotPositive_throwsIllegalArgumentException(final int value) {
        final var clusterer = new GridPositionClusterer();

        assertThrows(IllegalArgumentException.class, () -> clusterer.setMaxCells(value));
    }

    @Test
    void setRefinementMethod_whenNull_throwsIllegalArgumentException() {
        final var clusterer = new GridPositionClusterer();

        assertThrows(IllegalArgumentException.class, () -> clusterer.setRefinementMethod(null));
    }

    @Test
    void cluster_whenThreeClustersAndNoise_findsThemWithTheirSummaries() throws Exception {
        final var groups = groups();
        final var noise = noise();
        final var positions = ClusterTestData.shuffled(
                Stream.concat(groups.stream(), Stream.of(noise)).flatMap(List::stream).toList(), 1L);

        final var result = clusterer().cluster(positions);

        assertEquals(3, result.getClusters().size());
        assertEquals(noise.size(), result.getNoiseCount());
        assertEquals(noise.size(), result.getNoiseSumOfWeights());
        // groups are generated in decreasing order of size
        for (var i = 0; i < groups.size(); i++) {
            final var cluster = result.getClusters().get(i);
            assertFalse(cluster.isExact());
            assertEquals(groups.get(i).size(), cluster.getCount());
            assertEquals(groups.get(i).size(), cluster.getSumOfWeights());
            assertMatches(average(groups.get(i), PositionAveragingMethod.GEODESIC), cluster, MEAN_TOLERANCE);
            assertInside(cluster, groups.get(i));
        }
        assertEquals(positions.size(), result.getGlobal().getCount());
    }

    @Test
    void cluster_whenPositionsProvided_globalSummaryEqualsOneAccumulator() throws Exception {
        final var positions = Stream.concat(groups().stream(), Stream.of(noise())).flatMap(List::stream).toList();
        final var accumulator = new PositionAccumulator();
        positions.forEach(accumulator::add);

        final var global = clusterer().cluster(positions).getGlobal();

        assertEquals(accumulator.getCount(), global.getCount());
        assertEquals(accumulator.getSumOfWeights(), global.getSumOfWeights());
        assertEquals(accumulator.getMeanResultantLength(), global.getMeanResultantLength(), ROUNDING_TOLERANCE);
        assertEquals(0.0, distance(accumulator.getAverageEcefPosition(), global.getAverageEcefPosition()),
                MEAN_TOLERANCE);
        assertRelative(accumulator.getCovariance(), global.getCovariance(), ROUNDING_TOLERANCE);
        assertRelative(accumulator.getAverageCovariance(), global.getAverageCovariance(), ROUNDING_TOLERANCE);
    }

    @ParameterizedTest
    @CsvSource({"41.4,180.0", "41.4,-180.0", "90.0,0.0", "-90.0,0.0"})
    void cluster_whenClusterAtMeridianOrPole_keepsItInOnePiece(final double latitude, final double longitude)
            throws Exception {
        final var positions = gaussian(ClusterTestData.degrees(latitude, longitude, 100.0), 300, 5.0, 2L);

        final var result = clusterer().cluster(positions);

        assertEquals(1, result.getClusters().size());
        assertEquals(positions.size(), result.getClusters().get(0).getCount());
        assertEquals(0, result.getNoiseCount());
        assertMatches(average(positions, PositionAveragingMethod.GEODESIC), result.getClusters().get(0),
                Math.abs(latitude) < 90.0 ? MEAN_TOLERANCE : POLAR_MEAN_TOLERANCE);
    }

    @Test
    void cluster_whenInputShuffled_givesSameClusters() throws Exception {
        final var positions = Stream.concat(groups().stream(), Stream.of(noise())).flatMap(List::stream).toList();
        final var clusterer = clusterer();

        final var expected = clusterer.cluster(positions);
        final var result = clusterer.cluster(ClusterTestData.shuffled(positions, 3L));

        assertSameClustering(expected, result, MEAN_TOLERANCE);
    }

    @Test
    void cluster_whenClustersCloserThanCellSize_joinsThem() throws Exception {
        final var first = ClusterTestData.degrees(41.4, 2.2, 100.0);
        final var positions = new ArrayList<>(gaussian(first, 100, 1.0, 4L));
        positions.addAll(gaussian(ClusterTestData.offset(first, 0.0, 30.0, 0.0), 100, 1.0, 5L));

        final var result = clusterer().cluster(positions);

        assertEquals(1, result.getClusters().size());
        assertEquals(positions.size(), result.getClusters().get(0).getCount());
    }

    @Test
    void cluster_whenClusterOnCornerOfEightCells_findsItByItsNeighbourhood() throws Exception {
        final var ecefCenter = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(ClusterTestData.degrees(41.4, 2.2, 100.0), ecefCenter);
        final var x = Math.rint(ecefCenter.getX() / CELL_SIZE) * CELL_SIZE;
        final var y = Math.rint(ecefCenter.getY() / CELL_SIZE) * CELL_SIZE;
        final var z = Math.rint(ecefCenter.getZ() / CELL_SIZE) * CELL_SIZE;
        final var positions = new ArrayList<NEDPosition>();
        for (var i = 0; i < 8; i++) {
            final var position = new NEDPosition();
            ECEFtoNEDPositionConverter.convertECEFtoNED(new ECEFPosition(x + ((i & 1) == 0 ? -1.0 : 1.0),
                    y + ((i & 2) == 0 ? -1.0 : 1.0), z + ((i & 4) == 0 ? -1.0 : 1.0)), position);
            positions.add(position);
        }
        final var clusterer = GridPositionClusterer.builder().cellSize(CELL_SIZE).minCount(8.0).build();

        final var result = clusterer.cluster(positions);

        assertEquals(8, clusterer.getCellCount());
        assertEquals(1, result.getClusters().size());
        final var cluster = result.getClusters().get(0);
        assertEquals(8, cluster.getCount());
        assertEquals(x - CELL_SIZE, cluster.getMinEcefBound().getX(), ROUNDING_TOLERANCE);
        assertEquals(y - CELL_SIZE, cluster.getMinEcefBound().getY(), ROUNDING_TOLERANCE);
        assertEquals(z - CELL_SIZE, cluster.getMinEcefBound().getZ(), ROUNDING_TOLERANCE);
        assertEquals(x + CELL_SIZE, cluster.getMaxEcefBound().getX(), ROUNDING_TOLERANCE);
        assertEquals(y + CELL_SIZE, cluster.getMaxEcefBound().getY(), ROUNDING_TOLERANCE);
        assertEquals(z + CELL_SIZE, cluster.getMaxEcefBound().getZ(), ROUNDING_TOLERANCE);

        clusterer.setMinCount(9.0);
        assertTrue(clusterer.cluster().getClusters().isEmpty());
        assertEquals(8, clusterer.cluster().getNoiseCount());
    }

    @Test
    void add_whenMoreCellsThanAllowed_throwsPositionClusteringExceptionAndAddsNothing()
            throws PositionClusteringException {
        final var first = ClusterTestData.degrees(41.4, 2.2, 100.0);
        final var second = ClusterTestData.degrees(42.4, 2.2, 100.0);
        final var third = ClusterTestData.degrees(43.4, 2.2, 100.0);
        final var clusterer = GridPositionClusterer.builder().maxCells(2).build();
        clusterer.add(first);
        clusterer.add(second);

        assertThrows(PositionClusteringException.class, () -> clusterer.add(third));
        assertEquals(2, clusterer.getCellCount());
        assertEquals(2, clusterer.cluster().getGlobal().getCount());

        // a position of zero weight does not need a cell, and existing cells accept more positions
        clusterer.add(third, 0.0);
        clusterer.add(first);
        assertEquals(2, clusterer.getCellCount());
        assertEquals(3, clusterer.cluster().getGlobal().getCount());
        assertThrows(PositionClusteringException.class,
                () -> clusterer.cluster(List.of(first, second, third)));
    }

    @Test
    void clusterWeighted_whenWeightsReachMinCount_findsCluster() throws Exception {
        final var position = ClusterTestData.degrees(41.4, 2.2, 100.0);
        final var other = ClusterTestData.offset(position, 1.0, 1.0, 0.0);
        final var clusterer = clusterer();

        final var light = clusterer.cluster(List.of(position, other));
        final var heavy = clusterer.clusterWeighted(List.of(new WeightedPosition(position, 15.0),
                new WeightedPosition(other, 5.0), new WeightedPosition(ClusterTestData.degrees(0.0, 0.0, 0.0), 0.0)));

        assertTrue(light.getClusters().isEmpty());
        assertEquals(2, light.getNoiseCount());
        assertEquals(1, heavy.getClusters().size());
        assertEquals(2, heavy.getClusters().get(0).getCount());
        assertEquals(20.0, heavy.getClusters().get(0).getSumOfWeights());
        assertEquals(0, heavy.getNoiseCount());
        assertEquals(2, heavy.getGlobal().getCount());
    }

    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void cluster_whenNoPositions_givesEmptyResult(final boolean exactRefinement) throws PositionClusteringException {
        final var clusterer = GridPositionClusterer.builder().exactRefinement(exactRefinement).build();

        final var result = clusterer.cluster(Collections.emptyList());

        assertTrue(result.getClusters().isEmpty());
        assertEquals(0, result.getNoiseCount());
        assertEquals(0.0, result.getNoiseSumOfWeights());
        assertNull(result.getGlobal());
    }

    @Test
    void cluster_whenPositionsAddedOneByOne_equalsClusteringOfIterable() throws Exception {
        final var positions = Stream.concat(groups().stream(), Stream.of(noise())).flatMap(List::stream).toList();
        final var incremental = clusterer();
        final var instance = new NEDPosition();
        for (var i = 0; i < positions.size(); i++) {
            if (i % 2 == 0) {
                incremental.add(positions.get(i));
            } else {
                final var ecefPosition = new ECEFPosition();
                NEDtoECEFPositionConverter.convertNEDtoECEF(positions.get(i), ecefPosition);
                incremental.add(ecefPosition);
            }
        }
        // a source reusing one instance
        final Iterable<NEDPosition> source = () -> positions.stream().map(position -> {
            instance.setLatitude(position.getLatitude());
            instance.setLongitude(position.getLongitude());
            instance.setHeight(position.getHeight());
            return instance;
        }).iterator();

        final var expected = clusterer().cluster(source);

        assertSameClustering(expected, incremental.cluster(), MEAN_TOLERANCE);
        assertSameClustering(expected, incremental.cluster(), MEAN_TOLERANCE);
    }

    @Test
    void cluster_whenPopulationCovariance_usesIt() throws Exception {
        final var positions = gaussian(ClusterTestData.degrees(41.4, 2.2, 100.0), 100, 5.0, 6L);
        final var clusterer = clusterer();
        final var unbiased = clusterer.cluster(positions).getClusters().get(0).getCovariance();
        clusterer.setUnbiasedCovariance(false);

        final var population = clusterer.cluster().getClusters().get(0).getCovariance();

        assertRelative(unbiased.multiplyByScalarAndReturnNew(99.0 / 100.0), population, ROUNDING_TOLERANCE);
    }

    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void cluster_whenExactRefinement_equalsAveragerOverPositionsOfEachCluster(final PositionAveragingMethod method)
            throws Exception {
        final var groups = groups();
        final var positions = ClusterTestData.shuffled(
                Stream.concat(groups.stream(), Stream.of(noise())).flatMap(List::stream).toList(), 7L);
        final var clusterer = GridPositionClusterer.builder().cellSize(CELL_SIZE).minCount(MIN_COUNT)
                .exactRefinement(true).refinementMethod(method).build();

        final var result = clusterer.cluster(positions);

        assertEquals(3, result.getClusters().size());
        for (var i = 0; i < groups.size(); i++) {
            final var members = new IdentityHashMap<NEDPosition, Boolean>();
            groups.get(i).forEach(position -> members.put(position, true));
            final var cluster = result.getClusters().get(i);
            assertExact(average(positions.stream().filter(members::containsKey).toList(), method), cluster);
            assertEquals(groups.get(i).size(), cluster.getCount());
        }
        assertExact(average(positions, method), result.getGlobal());

        // without a source to be read again, results are approximate
        assertFalse(clusterer.cluster().getGlobal().isExact());
    }

    @Test
    void cluster_whenExactRefinement_readsSourceOncePerPassOfEachAverage() throws Exception {
        final var positions = gaussian(ClusterTestData.degrees(41.4, 2.2, 100.0), 100, 5.0, 8L);
        final var readings = new AtomicInteger();
        final Iterable<NEDPosition> source = () -> {
            readings.incrementAndGet();
            return positions.iterator();
        };
        final var clusterer = GridPositionClusterer.builder().exactRefinement(true)
                .refinementMethod(PositionAveragingMethod.ECEF).build();

        clusterer.cluster(source);

        // one clustering pass, and two passes for the only cluster and for the global summary
        assertEquals(5, readings.get());
    }

    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void clusterWeighted_whenAverageUndefined_reportsCountsWithoutPosition(final boolean exactRefinement)
            throws PositionClusteringException {
        final var positions = List.of(ClusterTestData.degrees(0.0, 0.0, 0.0),
                ClusterTestData.degrees(0.0, 180.0, 0.0));
        final var clusterer = GridPositionClusterer.builder().cellSize(1e8).minCount(1.0)
                .exactRefinement(exactRefinement).build();

        final var result = clusterer.cluster(positions);

        assertEquals(1, result.getClusters().size());
        assertEquals(2, result.getClusters().get(0).getCount());
        assertFalse(result.getClusters().get(0).isAverageDefined());
        assertFalse(result.getGlobal().isAverageDefined());
        assertEquals(exactRefinement, result.getGlobal().isExact());
    }

    @ParameterizedTest
    @CsvSource({"99,100", "101,100", "0,100"})
    void cluster_whenSourceChangesBetweenReadings_throwsPositionClusteringException(final int laterSize,
                                                                                   final int firstSize)
            throws Exception {
        final var positions = gaussian(ClusterTestData.degrees(41.4, 2.2, 100.0), 101, 5.0, 9L);
        final var readings = new AtomicInteger();
        final Iterable<NEDPosition> source =
                () -> positions.subList(0, readings.getAndIncrement() == 0 ? firstSize : laterSize).iterator();
        final var clusterer = GridPositionClusterer.builder().exactRefinement(true).build();

        assertThrows(PositionClusteringException.class, () -> clusterer.cluster(source));
    }

    @Test
    void cluster_whenSourceReturnsNullOnSecondReading_throwsIllegalArgumentException() throws Exception {
        final var positions = gaussian(ClusterTestData.degrees(41.4, 2.2, 100.0), 100, 5.0, 10L);
        final var invalid = new ArrayList<>(positions);
        invalid.set(50, null);
        final var readings = new AtomicInteger();
        final Iterable<NEDPosition> source = () -> {
            final Iterator<NEDPosition> iterator =
                    readings.getAndIncrement() == 0 ? positions.iterator() : invalid.iterator();
            return iterator;
        };
        final var clusterer = GridPositionClusterer.builder().exactRefinement(true).build();

        assertThrows(IllegalArgumentException.class, () -> clusterer.cluster(source));
    }

    @Test
    void clusterWeighted_whenSourceReturnsNullElementOnSecondReading_throwsIllegalArgumentException()
            throws Exception {
        final var samples = gaussian(ClusterTestData.degrees(41.4, 2.2, 100.0), 100, 5.0, 11L).stream()
                .map(position -> new WeightedPosition(position, 1.0))
                .toList();
        final var invalid = new ArrayList<>(samples);
        invalid.set(50, null);
        final var readings = new AtomicInteger();
        final Iterable<WeightedPosition> source =
                () -> (readings.getAndIncrement() == 0 ? samples : invalid).iterator();
        final var clusterer = GridPositionClusterer.builder().exactRefinement(true).build();

        assertThrows(IllegalArgumentException.class, () -> clusterer.clusterWeighted(source));
    }

    @Test
    void clusterWeighted_whenExactRefinementAndZeroWeight_ignoresThatPosition() throws Exception {
        final var samples = new ArrayList<>(gaussian(ClusterTestData.degrees(41.4, 2.2, 100.0), 100, 5.0, 12L)
                .stream()
                .map(position -> new WeightedPosition(position, 1.0))
                .toList());
        samples.add(new WeightedPosition(samples.get(0).position(), 0.0));
        final var clusterer = GridPositionClusterer.builder().exactRefinement(true).build();

        final var result = clusterer.clusterWeighted(samples);

        assertEquals(1, result.getClusters().size());
        assertEquals(100, result.getClusters().get(0).getCount());
        assertTrue(result.getClusters().get(0).isExact());
        assertEquals(100, result.getGlobal().getCount());
    }

    @Test
    void cluster_whenNullInput_throwsIllegalArgumentException() {
        final var clusterer = new GridPositionClusterer();
        final var positions = Collections.<NEDPosition>singletonList(null);
        final var samples = Collections.<WeightedPosition>singletonList(null);

        assertThrows(IllegalArgumentException.class, () -> clusterer.cluster((Iterable<NEDPosition>) null));
        assertThrows(IllegalArgumentException.class, () -> clusterer.clusterWeighted(null));
        assertThrows(IllegalArgumentException.class, () -> clusterer.cluster(positions));
        assertThrows(IllegalArgumentException.class, () -> clusterer.clusterWeighted(samples));
    }

    @Test
    void add_whenInvalidPosition_throwsIllegalArgumentExceptionAndAddsNothing() {
        final var clusterer = new GridPositionClusterer();
        final var position = ClusterTestData.degrees(41.4, 2.2, 100.0);

        assertThrows(IllegalArgumentException.class, () -> clusterer.add((NEDPosition) null));
        assertThrows(IllegalArgumentException.class, () -> clusterer.add((ECEFPosition) null));
        assertThrows(IllegalArgumentException.class,
                () -> clusterer.add(new NEDPosition(Double.NaN, 0.0, 0.0)));
        assertThrows(IllegalArgumentException.class, () -> clusterer.add(new NEDPosition(2.0, 0.0, 0.0)));
        assertThrows(IllegalArgumentException.class, () -> clusterer.add(position, -1.0));
        assertThrows(IllegalArgumentException.class, () -> clusterer.add(new ECEFPosition()));
        assertEquals(0, clusterer.getCellCount());
    }

    /**
     * Creates the clusterer used in most tests.
     *
     * @return a new clusterer.
     */
    private static GridPositionClusterer clusterer() {
        return GridPositionClusterer.builder().cellSize(CELL_SIZE).minCount(MIN_COUNT).build();
    }

    /**
     * Generates a cluster with equal north and east deviations.
     *
     * @param center    center.
     * @param count     number of positions.
     * @param deviation horizontal standard deviation, in meters.
     * @param seed      seed.
     * @return the positions.
     * @throws AlgebraException                 if generation fails.
     * @throws InvalidCovarianceMatrixException if generation fails.
     */
    private static List<NEDPosition> gaussian(final NEDPosition center, final int count, final double deviation,
                                              final long seed)
            throws AlgebraException, InvalidCovarianceMatrixException {
        return ClusterTestData.gaussianCluster(center, count,
                ClusterTestData.covariance(deviation, deviation, deviation), seed);
    }

    /**
     * Generates three clusters 1 km apart, in decreasing order of size.
     *
     * @return the positions of each cluster.
     * @throws AlgebraException                 if generation fails.
     * @throws InvalidCovarianceMatrixException if generation fails.
     */
    private static List<List<NEDPosition>> groups() throws AlgebraException, InvalidCovarianceMatrixException {
        final var center = ClusterTestData.degrees(41.4, 2.2, 100.0);
        return List.of(
                ClusterTestData.gaussianCluster(center, 500, ClusterTestData.covariance(8.0, 3.0, 2.0), 11L),
                ClusterTestData.gaussianCluster(ClusterTestData.offset(center, 1000.0, 0.0, 0.0), 400,
                        ClusterTestData.covariance(3.0, 8.0, 1.0), 12L),
                ClusterTestData.gaussianCluster(ClusterTestData.offset(center, 0.0, 1000.0, 0.0), 300,
                        ClusterTestData.covariance(5.0, 5.0, 5.0), 13L));
    }

    /**
     * Generates sparse noise far from the clusters.
     *
     * @return the positions.
     */
    private static List<NEDPosition> noise() {
        return ClusterTestData.uniformNoise(
                ClusterTestData.offset(ClusterTestData.degrees(41.4, 2.2, 100.0), 0.0, 20000.0, 0.0), 100, 5000.0,
                10.0, 14L);
    }

    /**
     * Averages positions held in memory.
     *
     * @param positions positions.
     * @param method    averaging method.
     * @return the averager, after estimating.
     * @throws NotReadyException          never.
     * @throws PositionAveragingException if the average cannot be computed.
     */
    private static PositionAverager average(final List<NEDPosition> positions, final PositionAveragingMethod method)
            throws NotReadyException, PositionAveragingException {
        final var averager = PositionAverager.builder().positions(positions).method(method).build();
        averager.estimate();
        return averager;
    }

    /**
     * Checks that the one-pass summary of a cluster is within tolerance of an exact average.
     *
     * @param expected      averager over the positions of the cluster.
     * @param cluster       cluster.
     * @param meanTolerance tolerance of the average position, in meters.
     * @throws AlgebraException if matrices cannot be subtracted.
     */
    private static void assertMatches(final PositionAverager expected, final PositionCluster cluster,
                                      final double meanTolerance) throws AlgebraException {
        assertEquals(0.0, distance(expected.getAverageEcefPosition(), cluster.getAverageEcefPosition()),
                meanTolerance);
        final var expectedHorizontal = expected.getCovariance().getSubmatrix(0, 0, 1, 1);
        final var horizontal = cluster.getCovariance().getSubmatrix(0, 0, 1, 1);
        assertRelative(expectedHorizontal, horizontal, COVARIANCE_TOLERANCE);
        assertEquals(expected.getCovariance().getElementAt(2, 2), cluster.getCovariance().getElementAt(2, 2),
                ROUNDING_TOLERANCE * expected.getCovariance().getElementAt(2, 2));
    }

    /**
     * Checks that a summary is identical to an average.
     *
     * @param expected averager over the positions of the cluster.
     * @param cluster  cluster.
     */
    private static void assertExact(final PositionAverager expected, final PositionCluster cluster) {
        assertTrue(cluster.isExact());
        assertNotNull(cluster.getAveragePosition());
        assertEquals(expected.getAveragePosition(), cluster.getAveragePosition());
        assertEquals(expected.getCovariance(), cluster.getCovariance());
        assertEquals(expected.getAverageCovariance(), cluster.getAverageCovariance());
    }

    /**
     * Checks that two results have the same clusters, noise and global summary.
     *
     * @param expected      expected result.
     * @param result        result.
     * @param meanTolerance tolerance of average positions, in meters.
     * @throws AlgebraException if matrices cannot be subtracted.
     */
    private static void assertSameClustering(final PositionClustering expected, final PositionClustering result,
                                             final double meanTolerance) throws AlgebraException {
        assertEquals(expected.getNoiseCount(), result.getNoiseCount());
        assertEquals(expected.getClusters().size(), result.getClusters().size());
        final var expectedSummaries = new ArrayList<>(expected.getClusters());
        expectedSummaries.add(expected.getGlobal());
        final var summaries = new ArrayList<>(result.getClusters());
        summaries.add(result.getGlobal());
        for (var i = 0; i < summaries.size(); i++) {
            final var first = expectedSummaries.get(i);
            final var second = summaries.get(i);
            assertEquals(first.getCount(), second.getCount());
            assertEquals(first.getMinEcefBound(), second.getMinEcefBound());
            assertEquals(first.getMaxEcefBound(), second.getMaxEcefBound());
            assertEquals(0.0, distance(first.getAverageEcefPosition(), second.getAverageEcefPosition()),
                    meanTolerance);
            // latitudes and longitudes go through a conversion in part of the inputs
            assertRelative(first.getCovariance(), second.getCovariance(), 1e-6);
        }
    }

    /**
     * Checks that positions are within the bounds of a cluster.
     *
     * @param cluster   cluster.
     * @param positions positions.
     */
    private static void assertInside(final PositionCluster cluster, final List<NEDPosition> positions) {
        final var min = cluster.getMinEcefBound();
        final var max = cluster.getMaxEcefBound();
        for (final var position : positions) {
            final var ecefPosition = new ECEFPosition();
            NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecefPosition);
            assertTrue(ecefPosition.getX() >= min.getX() && ecefPosition.getX() <= max.getX());
            assertTrue(ecefPosition.getY() >= min.getY() && ecefPosition.getY() <= max.getY());
            assertTrue(ecefPosition.getZ() >= min.getZ() && ecefPosition.getZ() <= max.getZ());
        }
    }

    /**
     * Checks that two matrices differ by less than a fraction of the norm of the first one.
     *
     * @param expected  expected matrix.
     * @param result    result.
     * @param tolerance relative tolerance.
     * @throws AlgebraException if matrices cannot be subtracted.
     */
    private static void assertRelative(final Matrix expected, final Matrix result, final double tolerance)
            throws AlgebraException {
        assertEquals(0.0, Utils.normF(expected.subtractAndReturnNew(result)), tolerance * Utils.normF(expected));
    }

    /**
     * Gets the distance between two positions.
     *
     * @param first  first position.
     * @param second second position.
     * @return the distance, in meters.
     */
    private static double distance(final ECEFPosition first, final ECEFPosition second) {
        return first.getPosition().distanceTo(second.getPosition());
    }
}
