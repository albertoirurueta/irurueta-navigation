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
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.statistics.InvalidCovarianceMatrixException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import java.util.List;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Compares the results of {@link GridPositionClusterer} and {@link DbscanPositionClusterer}, used through
 * {@link PositionClusterer}.
 */
class PositionClustererComparisonTest {

    /**
     * Side of the cells of the grid and radius of DBSCAN for well separated clusters, in meters.
     */
    private static final double SCALE = 50.0;

    /**
     * Minimum count of both clusterers.
     */
    private static final double MIN_COUNT = 20.0;

    /**
     * Height of the positions, in meters.
     */
    private static final double HEIGHT = 100.0;

    /**
     * Tolerance of the one-pass mean of a cluster, spread a few meters, in meters.
     */
    private static final double MEAN_TOLERANCE = 3e-6;

    /**
     * Tolerance of the one-pass mean of all positions, spread a few kilometers, in meters.
     */
    private static final double GLOBAL_MEAN_TOLERANCE = 2e-3;

    /**
     * Relative tolerance of the one-pass horizontal covariance, also used for the terms crossing it with the height.
     */
    private static final double COVARIANCE_TOLERANCE = 1e-4;

    /**
     * Relative tolerance of values differing only by rounding errors.
     */
    private static final double ROUNDING_TOLERANCE = 1e-9;

    /**
     * Tolerance of mean positions differing only by rounding errors, in meters.
     */
    private static final double ROUNDING_MEAN_TOLERANCE = 1e-8;

    /**
     * Side of the cells in the case where both clusterers differ, in meters.
     */
    private static final double COARSE_CELL_SIZE = 100.0;

    /**
     * Radius of DBSCAN in the case where both clusterers differ, in meters.
     */
    private static final double FINE_RADIUS = 10.0;

    /**
     * Distance between the clusters in the case where both clusterers differ, in meters.
     */
    private static final double CLOSE_DISTANCE = 40.0;

    @ParameterizedTest
    @CsvSource({"41.4, 2.2", "-17.0, 180.0"})
    void cluster_whenClustersWellSeparated_bothAgreeWithinOnePassTolerances(final double latitude,
                                                                          final double longitude)
            throws Exception {
        final var groups = groups(latitude, longitude);
        final var positions = positions(groups, latitude, longitude);

        final var grid = cluster(grid(SCALE).build(), positions);
        final var dbscan = cluster(dbscan(SCALE), positions);

        assertSameCounts(dbscan, grid);
        assertEquals(groups.size(), grid.getClusters().size());
        for (var i = 0; i < groups.size(); i++) {
            final var cluster = grid.getClusters().get(i);
            assertFalse(cluster.isExact());
            assertEquals(groups.get(i).size(), cluster.getCount());
            assertWithinOnePassTolerances(dbscan.getClusters().get(i), cluster, MEAN_TOLERANCE);
        }
        assertWithinOnePassTolerances(dbscan.getGlobal(), grid.getGlobal(), GLOBAL_MEAN_TOLERANCE);
    }

    @ParameterizedTest
    @CsvSource({"41.4, 2.2", "-17.0, 180.0"})
    void cluster_whenGridRefinedExactly_bothAgreeWithinRoundingError(final double latitude, final double longitude)
            throws Exception {
        final var positions = positions(groups(latitude, longitude), latitude, longitude);

        final var grid = cluster(grid(SCALE).exactRefinement(true).build(), positions);
        final var dbscan = cluster(dbscan(SCALE), positions);

        assertSameCounts(dbscan, grid);
        for (var i = 0; i < grid.getClusters().size(); i++) {
            assertWithinRoundingError(dbscan.getClusters().get(i), grid.getClusters().get(i));
        }
        assertWithinRoundingError(dbscan.getGlobal(), grid.getGlobal());
    }

    @Test
    void cluster_whenClustersCloserThanOneCellAndFartherThanRadius_onlyDbscanSeparatesThem() throws Exception {
        final var center = ClusterTestData.degrees(41.4, 2.2, HEIGHT);
        final var deviations = ClusterTestData.covariance(1.0, 1.0, 1.0);
        final var first = ClusterTestData.gaussianCluster(center, 300, deviations, 21L);
        final var second = ClusterTestData.gaussianCluster(
                ClusterTestData.offset(center, 0.0, CLOSE_DISTANCE, 0.0), 200, deviations, 22L);
        final var positions = ClusterTestData.shuffled(
                Stream.concat(first.stream(), second.stream()).toList(), 23L);

        final var grid = cluster(grid(COARSE_CELL_SIZE).build(), positions);
        final var dbscan = cluster(dbscan(FINE_RADIUS), positions);

        assertEquals(1, grid.getClusters().size());
        assertEquals(positions.size(), grid.getClusters().getFirst().getCount());
        assertEquals(2, dbscan.getClusters().size());
        assertEquals(first.size(), dbscan.getClusters().getFirst().getCount());
        assertEquals(second.size(), dbscan.getClusters().getLast().getCount());
        assertEquals(0, grid.getNoiseCount());
        assertEquals(0, dbscan.getNoiseCount());
    }

    /**
     * Clusters positions with any implementation.
     *
     * @param clusterer clusterer.
     * @param positions positions.
     * @return the result.
     * @throws PositionClusteringException if clustering fails.
     */
    private static PositionClustering cluster(final PositionClusterer clusterer, final List<NEDPosition> positions)
            throws PositionClusteringException {
        return clusterer.cluster(positions);
    }

    /**
     * Creates a builder of grid clusterers.
     *
     * @param cellSize side of the cells, in meters.
     * @return a new builder.
     */
    private static GridPositionClusterer.Builder grid(final double cellSize) {
        return GridPositionClusterer.builder().cellSize(cellSize).minCount(MIN_COUNT);
    }

    /**
     * Creates a DBSCAN clusterer.
     *
     * @param radius radius, in meters.
     * @return a new clusterer.
     */
    private static DbscanPositionClusterer dbscan(final double radius) {
        return DbscanPositionClusterer.builder().radius(radius).minCount(MIN_COUNT).build();
    }

    /**
     * Generates three clusters of a few meters, 1 km apart, in decreasing order of size.
     *
     * @param latitude  latitude of the first cluster, in degrees.
     * @param longitude longitude of the first cluster, in degrees.
     * @return the positions of each cluster.
     * @throws AlgebraException                 if generation fails.
     * @throws InvalidCovarianceMatrixException if generation fails.
     */
    private static List<List<NEDPosition>> groups(final double latitude, final double longitude)
            throws AlgebraException, InvalidCovarianceMatrixException {
        final var center = ClusterTestData.degrees(latitude, longitude, HEIGHT);
        return List.of(
                ClusterTestData.gaussianCluster(center, 500, ClusterTestData.covariance(8.0, 3.0, 2.0), 11L),
                ClusterTestData.gaussianCluster(ClusterTestData.offset(center, 1000.0, 0.0, 0.0), 400,
                        ClusterTestData.covariance(3.0, 8.0, 1.0), 12L),
                ClusterTestData.gaussianCluster(ClusterTestData.offset(center, 0.0, 1000.0, 0.0), 300,
                        ClusterTestData.covariance(5.0, 5.0, 5.0), 13L));
    }

    /**
     * Mixes the positions of the clusters with sparse noise a few kilometers away from them.
     *
     * @param groups    positions of each cluster.
     * @param latitude  latitude of the first cluster, in degrees.
     * @param longitude longitude of the first cluster, in degrees.
     * @return all the positions, shuffled.
     */
    private static List<NEDPosition> positions(final List<List<NEDPosition>> groups, final double latitude,
                                               final double longitude) {
        final var noise = ClusterTestData.uniformNoise(ClusterTestData.offset(
                ClusterTestData.degrees(latitude, longitude, HEIGHT), 0.0, 6000.0, 0.0), 50, 3000.0, 10.0, 14L);
        return ClusterTestData.shuffled(
                Stream.concat(groups.stream(), Stream.of(noise)).flatMap(List::stream).toList(), 15L);
    }

    /**
     * Checks that two results have the same number of clusters and equal counts.
     *
     * @param expected expected result.
     * @param result   result.
     */
    private static void assertSameCounts(final PositionClustering expected, final PositionClustering result) {
        assertEquals(expected.getClusters().size(), result.getClusters().size());
        assertEquals(expected.getClusters().stream().map(PositionCluster::getCount).toList(),
                result.getClusters().stream().map(PositionCluster::getCount).toList());
        assertEquals(expected.getNoiseCount(), result.getNoiseCount());
        assertEquals(expected.getGlobal().getCount(), result.getGlobal().getCount());
    }

    /**
     * Checks that a one-pass summary is within tolerance of an exact one.
     *
     * @param expected      exact summary.
     * @param result        one-pass summary.
     * @param meanTolerance tolerance of the average position, in meters.
     * @throws AlgebraException if matrices cannot be subtracted.
     */
    private static void assertWithinOnePassTolerances(final PositionCluster expected, final PositionCluster result,
                                                      final double meanTolerance) throws AlgebraException {
        assertTrue(expected.isExact());
        assertEquals(0.0, distance(expected, result), meanTolerance);
        assertCovarianceWithinOnePassTolerances(expected.getCovariance(), result.getCovariance());
        assertCovarianceWithinOnePassTolerances(expected.getAverageCovariance(), result.getAverageCovariance());
    }

    /**
     * Checks that a one-pass covariance is within tolerance of an exact one: the horizontal block and the terms crossing
     * it with the height relative to the norm of the horizontal block, and the height variance within rounding error.
     *
     * @param expected exact covariance, in NED axes.
     * @param result   one-pass covariance, in NED axes.
     * @throws AlgebraException if matrices cannot be subtracted.
     */
    private static void assertCovarianceWithinOnePassTolerances(final Matrix expected, final Matrix result)
            throws AlgebraException {
        final var horizontal = expected.getSubmatrix(0, 0, 1, 1);
        final var tolerance = COVARIANCE_TOLERANCE * Utils.normF(horizontal);
        assertEquals(0.0, Utils.normF(horizontal.subtractAndReturnNew(result.getSubmatrix(0, 0, 1, 1))), tolerance);
        assertEquals(expected.getElementAt(0, 2), result.getElementAt(0, 2), tolerance);
        assertEquals(expected.getElementAt(1, 2), result.getElementAt(1, 2), tolerance);
        assertEquals(expected.getElementAt(2, 2), result.getElementAt(2, 2),
                ROUNDING_TOLERANCE * expected.getElementAt(2, 2));
    }

    /**
     * Checks that two exact summaries differ only by rounding errors.
     *
     * @param expected expected summary.
     * @param result   result.
     * @throws AlgebraException if matrices cannot be subtracted.
     */
    private static void assertWithinRoundingError(final PositionCluster expected, final PositionCluster result)
            throws AlgebraException {
        assertTrue(expected.isExact());
        assertTrue(result.isExact());
        assertEquals(0.0, distance(expected, result), ROUNDING_MEAN_TOLERANCE);
        assertEquals(0.0, Utils.normF(expected.getCovariance().subtractAndReturnNew(result.getCovariance())),
                ROUNDING_TOLERANCE * Utils.normF(expected.getCovariance()));
        assertEquals(0.0,
                Utils.normF(expected.getAverageCovariance().subtractAndReturnNew(result.getAverageCovariance())),
                ROUNDING_TOLERANCE * Utils.normF(expected.getAverageCovariance()));
    }

    /**
     * Gets the distance between the average positions of two summaries.
     *
     * @param first  first summary.
     * @param second second summary.
     * @return the distance, in meters.
     */
    private static double distance(final PositionCluster first, final PositionCluster second) {
        return first.getAverageEcefPosition().getPosition()
                .distanceTo(second.getAverageEcefPosition().getPosition());
    }
}
