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
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.KDTree3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.averaging.PositionAverager;
import com.irurueta.navigation.averaging.PositionAveragingException;
import com.irurueta.navigation.averaging.PositionAveragingMethod;
import com.irurueta.navigation.averaging.WeightedPosition;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.statistics.InvalidCovarianceMatrixException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Iterator;
import java.util.List;
import java.util.Random;

import static com.irurueta.navigation.clustering.ClusterTestData.covariance;
import static com.irurueta.navigation.clustering.ClusterTestData.degrees;
import static com.irurueta.navigation.clustering.ClusterTestData.gaussianCluster;
import static com.irurueta.navigation.clustering.ClusterTestData.offset;
import static com.irurueta.navigation.clustering.ClusterTestData.shuffled;
import static com.irurueta.navigation.clustering.ClusterTestData.uniformNoise;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link DbscanPositionClusterer}.
 */
class DbscanPositionClustererTest {

    /**
     * Radius used with synthetic clusters, in meters.
     */
    private static final double RADIUS = 50.0;

    /**
     * Minimum count used with synthetic clusters.
     */
    private static final double MIN_COUNT = 5.0;

    /**
     * Radius used with positions placed on a line, in meters.
     */
    private static final double LINE_RADIUS = 10.0;

    /**
     * Center of the first cluster and origin of lines.
     */
    private static final NEDPosition CENTER = degrees(41.39, 2.17, 50.0);

    /**
     * Centers of the synthetic clusters.
     */
    private static final List<NEDPosition> CENTERS = List.of(CENTER, degrees(41.41, 2.20, 80.0),
            degrees(41.37, 2.12, 10.0));

    /**
     * Number of positions of each synthetic cluster.
     */
    private static final int[] COUNTS = {200, 150, 100};

    /**
     * Number of noise positions.
     */
    private static final int NOISE_COUNT = 30;

    /**
     * East offsets, in meters, of the first group of the border case.
     */
    private static final double[] FIRST_GROUP = {0.0, 0.5, 1.0, 3.0};

    /**
     * East offsets, in meters, of the second group of the border case.
     */
    private static final double[] SECOND_GROUP = {21.0, 23.0, 23.5, 24.0};

    /**
     * East offset, in meters, of the position between both groups.
     */
    private static final double BORDER = 12.0;

    /**
     * Minimum count of the border case.
     */
    private static final double BORDER_MIN_COUNT = 4.0;

    /**
     * The tree of geometry returns indices of the given collection and includes points at exactly the radius, which the
     * clusterer relies on.
     */
    @Test
    void cluster_whenTreeQueried_indicesFollowCollectionAndRadiusIsInclusive() {
        final var randomizer = new UniformRandomizer(new Random(1));
        final var points = new ArrayList<Point3D>();
        final var base = 4.0e6;
        for (var i = 0; i < 500; i++) {
            points.add(new InhomogeneousPoint3D(base + randomizer.nextDouble(-20.0, 20.0),
                    base + randomizer.nextDouble(-20.0, 20.0), base + randomizer.nextDouble(-20.0, 20.0)));
        }
        // integer offsets whose distance to the query is exactly 5, and duplicated points
        final var query = new InhomogeneousPoint3D(base + 100.0, base, base);
        points.add(query);
        points.add(new InhomogeneousPoint3D(base + 103.0, base + 4.0, base));
        points.add(new InhomogeneousPoint3D(base + 100.0, base - 3.0, base - 4.0));
        points.add(new InhomogeneousPoint3D(base + 95.0, base, base));
        points.add(new InhomogeneousPoint3D(query));
        Collections.shuffle(points, new Random(2));
        final var tree = new KDTree3D(points);
        final var found = new int[points.size()];
        final var radius = 5.0;

        for (final var point : points) {
            final var count = tree.locateNear(point, radius, found, found.length);

            final var actual = Arrays.copyOf(found, count);
            Arrays.sort(actual);
            final var expected = new ArrayList<Integer>();
            for (var i = 0; i < points.size(); i++) {
                if (points.get(i).distanceTo(point) <= radius) {
                    expected.add(i);
                }
            }
            assertArrayEquals(expected.stream().mapToInt(Integer::intValue).toArray(), actual);
        }
        assertEquals(5, tree.locateNear(query, radius, found, found.length));
    }

    /**
     * Separated clusters are found with their exact count, average and covariance, and the rest is noise.
     */
    @Test
    void cluster_whenSeparatedClustersAndNoise_returnsExactSummaries() throws Exception {
        final var clusters = syntheticClusters();
        final var noise = uniformNoise(CENTER, NOISE_COUNT, 20000.0, 100.0, 7);
        final var positions = new ArrayList<NEDPosition>();
        clusters.forEach(positions::addAll);
        positions.addAll(noise);

        final var result = clusterer(RADIUS, MIN_COUNT).cluster(positions);

        assertEquals(CENTERS.size(), result.getClusters().size());
        for (var i = 0; i < clusters.size(); i++) {
            assertSummary(result.getClusters().get(i), clusters.get(i), PositionAveragingMethod.GEODESIC);
        }
        assertEquals(NOISE_COUNT, result.getNoiseCount());
        assertEquals(NOISE_COUNT, result.getNoiseSumOfWeights());
        assertSummary(result.getGlobal(), positions, PositionAveragingMethod.GEODESIC);
    }

    /**
     * The averaging method and the covariance normalization are applied to the summaries.
     */
    @Test
    void cluster_whenMethodAndNormalizationSet_summariesUseThem() throws Exception {
        final var positions = syntheticClusters().getFirst();
        final var clusterer = clusterer(RADIUS, MIN_COUNT);
        clusterer.setAveragingMethod(PositionAveragingMethod.ECEF);
        clusterer.setUnbiasedCovariance(false);

        final var result = clusterer.cluster(positions);

        final var averager = PositionAverager.builder().positions(positions).method(PositionAveragingMethod.ECEF)
                .unbiasedCovariance(false).build();
        averager.estimate();
        assertEquals(1, result.getClusters().size());
        final var cluster = result.getClusters().getFirst();
        assertEquals(averager.getAveragePosition(), cluster.getAveragePosition());
        assertEquals(averager.getCovariance(), cluster.getCovariance());
    }

    /**
     * The order of the positions does not change clusters without border positions.
     */
    @Test
    void cluster_whenInputShuffled_returnsSameClusters() throws Exception {
        final var positions = new ArrayList<NEDPosition>();
        syntheticClusters().forEach(positions::addAll);
        final var clusterer = clusterer(RADIUS, MIN_COUNT);

        final var expected = clusterer.cluster(positions);
        final var result = clusterer.cluster(shuffled(positions, 3));

        assertEquals(expected.getClusters().size(), result.getClusters().size());
        for (var i = 0; i < expected.getClusters().size(); i++) {
            final var first = expected.getClusters().get(i);
            final var second = result.getClusters().get(i);
            assertEquals(first.getCount(), second.getCount());
            assertEquals(first.getMinEcefBound(), second.getMinEcefBound());
            assertEquals(first.getMaxEcefBound(), second.getMaxEcefBound());
            assertEquals(0.0, first.getAverageEcefPosition().getPosition()
                    .distanceTo(second.getAverageEcefPosition().getPosition()), 1e-6);
        }
    }

    /**
     * A cluster across the &plusmn;180&deg; meridian or around a pole is in one piece.
     */
    @Test
    void cluster_whenAtMeridianOrPoles_returnsOneCluster() throws Exception {
        final var centers = List.of(degrees(10.0, 180.0, 0.0), degrees(90.0, 0.0, 0.0), degrees(-90.0, 0.0, 0.0));
        for (final var center : centers) {
            final var positions = gaussianCluster(center, 200, covariance(10.0, 10.0, 2.0), 11);

            final var result = clusterer(RADIUS, MIN_COUNT).cluster(positions);

            assertEquals(1, result.getClusters().size());
            assertSummary(result.getClusters().getFirst(), positions, PositionAveragingMethod.GEODESIC);
            assertEquals(0, result.getNoiseCount());
        }
    }

    /**
     * A chain of close positions is one cluster.
     */
    @Test
    void cluster_whenChainOfClosePositions_returnsOneCluster() throws PositionClusteringException {
        final var positions = line(0.0, 8.0, 16.0, 24.0, 32.0, 40.0, 48.0);

        final var result = clusterer(LINE_RADIUS, 2.0).cluster(shuffled(positions, 5));

        assertEquals(1, result.getClusters().size());
        assertEquals(positions.size(), result.getClusters().getFirst().getCount());
    }

    /**
     * A gap wider than the radius splits a chain.
     */
    @Test
    void cluster_whenGapWiderThanRadius_splitsChain() throws PositionClusteringException {
        final var positions = line(0.0, 8.0, 16.0, 28.0, 36.0);

        final var result = clusterer(LINE_RADIUS, 2.0).cluster(positions);

        assertEquals(2, result.getClusters().size());
        assertEquals(3, result.getClusters().get(0).getCount());
        assertEquals(2, result.getClusters().get(1).getCount());
        assertEquals(0, result.getNoiseCount());
    }

    /**
     * Differences of height take part in distances.
     */
    @Test
    void cluster_whenPositionsSeparatedByHeight_usesChordDistance() throws PositionClusteringException {
        final var positions = List.of(CENTER, offset(CENTER, 0.0, 0.0, -20.0));

        assertEquals(2, clusterer(LINE_RADIUS, 2.0).cluster(positions).getNoiseCount());
        assertEquals(1, clusterer(25.0, 2.0).cluster(positions).getClusters().size());
    }

    /**
     * Density is measured with weights, which are also used in the summaries.
     */
    @Test
    void clusterWeighted_whenWeightsReachMinCount_returnsWeightedCluster() throws Exception {
        final var heavy = List.of(new WeightedPosition(CENTER, 6.0),
                new WeightedPosition(offset(CENTER, 0.0, 5.0, 0.0), 5.0));
        final var lone = new WeightedPosition(offset(CENTER, 0.0, 500.0, 0.0), 4.0);
        final var input = new ArrayList<>(heavy);
        input.add(lone);

        final var result = clusterer(LINE_RADIUS, 10.0).clusterWeighted(input);

        assertEquals(1, result.getClusters().size());
        final var cluster = result.getClusters().getFirst();
        assertEquals(2, cluster.getCount());
        assertEquals(11.0, cluster.getSumOfWeights());
        final var averager = PositionAverager.builder().weightedPositionSource(heavy).build();
        averager.estimate();
        assertEquals(averager.getAveragePosition(), cluster.getAveragePosition());
        assertEquals(averager.getCovariance(), cluster.getCovariance());
        assertEquals(1, result.getNoiseCount());
        assertEquals(4.0, result.getNoiseSumOfWeights());
        assertEquals(3, result.getGlobal().getCount());
        assertEquals(15.0, result.getGlobal().getSumOfWeights());
    }

    /**
     * Positions of zero weight are not counted and do not connect others.
     */
    @Test
    void clusterWeighted_whenZeroWeight_dropsPosition() throws PositionClusteringException {
        final var positions = line(0.0, 8.0, 16.0);
        final var input = List.of(new WeightedPosition(positions.get(0), 2.0),
                new WeightedPosition(positions.get(1), 0.0), new WeightedPosition(positions.get(2), 2.0));

        final var result = clusterer(LINE_RADIUS, 2.0).clusterWeighted(input);

        assertEquals(2, result.getClusters().size());
        assertEquals(0, result.getNoiseCount());
        assertEquals(2, result.getGlobal().getCount());
    }

    /**
     * Fewer positions than the minimum count are all noise.
     */
    @Test
    void cluster_whenFewerPositionsThanMinCount_returnsOnlyNoise() throws PositionClusteringException {
        final var positions = line(0.0, 1.0, 2.0, 3.0);

        final var result = clusterer(LINE_RADIUS, MIN_COUNT).cluster(positions);

        assertTrue(result.getClusters().isEmpty());
        assertEquals(positions.size(), result.getNoiseCount());
        assertEquals(positions.size(), result.getGlobal().getCount());
        assertTrue(result.getGlobal().isExact());
    }

    /**
     * No positions, or only positions of zero weight, give an empty result.
     */
    @Test
    void cluster_whenNoPositions_returnsEmptyResult() throws PositionClusteringException {
        final var clusterer = clusterer(LINE_RADIUS, 1.0);

        for (final var result : List.of(clusterer.cluster(List.of()),
                clusterer.clusterWeighted(List.of(new WeightedPosition(CENTER, 0.0))))) {
            assertTrue(result.getClusters().isEmpty());
            assertEquals(0, result.getNoiseCount());
            assertEquals(0.0, result.getNoiseSumOfWeights());
            assertNull(result.getGlobal());
        }
    }

    /**
     * One or two positions, too few for a tree, are clustered with a scan.
     */
    @Test
    void cluster_whenOneOrTwoPositions_returnsClusters() throws PositionClusteringException {
        final var one = clusterer(LINE_RADIUS, 1.0).cluster(List.of(CENTER));
        assertEquals(1, one.getClusters().size());
        assertEquals(CENTER, one.getClusters().getFirst().getAveragePosition());

        final var close = clusterer(LINE_RADIUS, 2.0).cluster(line(0.0, 5.0));
        assertEquals(1, close.getClusters().size());
        assertEquals(2, close.getClusters().getFirst().getCount());

        final var far = clusterer(LINE_RADIUS, 1.0).cluster(line(0.0, 50.0));
        assertEquals(2, far.getClusters().size());
    }

    /**
     * A border position joins the first cluster that reaches it, and core positions do not depend on the order.
     */
    @Test
    void cluster_whenBorderPositionBetweenClusters_assignsItByInputOrder() throws Exception {
        final var first = line(FIRST_GROUP);
        final var second = line(SECOND_GROUP);
        final var border = line(BORDER).getFirst();
        final var clusterer = clusterer(LINE_RADIUS, BORDER_MIN_COUNT);

        // the border position is visited before and after the core positions
        for (final var borderFirst : new boolean[]{true, false}) {
            for (final var firstGroupFirst : new boolean[]{true, false}) {
                final var positions = new ArrayList<NEDPosition>();
                positions.addAll(firstGroupFirst ? first : second);
                positions.addAll(firstGroupFirst ? second : first);
                positions.add(borderFirst ? 0 : positions.size(), border);

                final var result = clusterer.cluster(positions);

                assertEquals(0, result.getNoiseCount());
                assertClusters(result, firstGroupFirst ? withBorder(first, border) : first,
                        firstGroupFirst ? second : withBorder(second, border));
            }
        }
    }

    /**
     * The positions are read once and may reuse one instance.
     */
    @Test
    void cluster_whenSourceReusesInstance_copiesPositions() throws Exception {
        final var positions = syntheticClusters().getFirst();
        final var iterations = new int[1];
        final var shared = new NEDPosition();
        final Iterable<NEDPosition> source = () -> {
            iterations[0]++;
            final var iterator = positions.iterator();
            return new Iterator<>() {
                @Override
                public boolean hasNext() {
                    return iterator.hasNext();
                }

                @Override
                public NEDPosition next() {
                    final var next = iterator.next();
                    shared.setLatitude(next.getLatitude());
                    shared.setLongitude(next.getLongitude());
                    shared.setHeight(next.getHeight());
                    return shared;
                }
            };
        };

        final var result = clusterer(RADIUS, MIN_COUNT).cluster(source);

        assertEquals(1, iterations[0]);
        assertSummary(result.getClusters().getFirst(), positions, PositionAveragingMethod.GEODESIC);
    }

    /**
     * An undefined average does not make the clustering fail.
     */
    @Test
    void cluster_whenAverageUndefined_returnsSummaryWithoutAverage() throws PositionClusteringException {
        final var positions = List.of(degrees(0.0, 0.0, 0.0), degrees(0.0, 180.0, 0.0));

        final var result = clusterer(2.0e7, 2.0).cluster(positions);

        assertEquals(1, result.getClusters().size());
        assertEquals(2, result.getClusters().getFirst().getCount());
        assertFalse(result.getClusters().getFirst().isAverageDefined());
        assertFalse(result.getGlobal().isAverageDefined());
    }

    /**
     * Invalid inputs are rejected.
     */
    @Test
    void cluster_whenInvalidInput_throwsIllegalArgumentException() {
        final var clusterer = clusterer(RADIUS, MIN_COUNT);
        final var nanPosition = new NEDPosition(Double.NaN, 0.0, 0.0);
        final var invalidLatitude = new NEDPosition(2.0, 0.0, 0.0);

        assertThrows(IllegalArgumentException.class, () -> clusterer.cluster(null));
        assertThrows(IllegalArgumentException.class, () -> clusterer.clusterWeighted(null));
        assertThrows(IllegalArgumentException.class, () -> clusterer.cluster(Collections.singletonList(null)));
        assertThrows(IllegalArgumentException.class,
                () -> clusterer.clusterWeighted(Collections.singletonList(null)));
        assertThrows(IllegalArgumentException.class, () -> clusterer.cluster(List.of(nanPosition)));
        assertThrows(IllegalArgumentException.class, () -> clusterer.cluster(List.of(invalidLatitude)));
        assertThrows(IllegalArgumentException.class,
                () -> clusterer.clusterWeighted(List.of(new WeightedPosition(null, 1.0))));
        assertThrows(IllegalArgumentException.class,
                () -> clusterer.clusterWeighted(List.of(new WeightedPosition(CENTER, -1.0))));
        assertThrows(IllegalArgumentException.class,
                () -> clusterer.clusterWeighted(List.of(new WeightedPosition(CENTER, Double.NaN))));
    }

    /**
     * The default settings are set.
     */
    @Test
    void constructor_whenNoArguments_hasDefaultSettings() {
        final var clusterer = new DbscanPositionClusterer();

        assertEquals(DbscanPositionClusterer.DEFAULT_RADIUS, clusterer.getRadius());
        assertEquals(DbscanPositionClusterer.DEFAULT_MIN_COUNT, clusterer.getMinCount());
        assertEquals(DbscanPositionClusterer.DEFAULT_AVERAGING_METHOD, clusterer.getAveragingMethod());
        assertSame(Geodesic.WGS84, clusterer.getGeodesic());
        assertTrue(clusterer.isUnbiasedCovariance());
    }

    /**
     * The builder sets every value.
     */
    @Test
    void builder_whenAllValuesProvided_setsThem() {
        final var geodesic = new Geodesic(6378388.0, 1.0 / 297.0);

        final var clusterer = DbscanPositionClusterer.builder().unbiasedCovariance(false).geodesic(geodesic)
                .averagingMethod(PositionAveragingMethod.N_VECTOR).minCount(MIN_COUNT).radius(RADIUS).build();

        assertEquals(RADIUS, clusterer.getRadius());
        assertEquals(MIN_COUNT, clusterer.getMinCount());
        assertEquals(PositionAveragingMethod.N_VECTOR, clusterer.getAveragingMethod());
        assertSame(geodesic, clusterer.getGeodesic());
        assertFalse(clusterer.isUnbiasedCovariance());
        assertNotNull(DbscanPositionClusterer.builder().build());
    }

    /**
     * Invalid settings are rejected by the setters and the builder.
     */
    @Test
    void setRadius_whenInvalidSettings_throwsIllegalArgumentException() {
        final var clusterer = new DbscanPositionClusterer();

        for (final var value : new double[]{0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> clusterer.setRadius(value));
            assertThrows(IllegalArgumentException.class, () -> clusterer.setMinCount(value));
        }
        assertThrows(IllegalArgumentException.class, () -> clusterer.setAveragingMethod(null));
        assertThrows(IllegalArgumentException.class, () -> clusterer.setGeodesic(null));
        final var builder = DbscanPositionClusterer.builder().radius(-1.0);
        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Creates a clusterer.
     *
     * @param radius   radius, in meters.
     * @param minCount minimum count.
     * @return a new clusterer.
     */
    private static DbscanPositionClusterer clusterer(final double radius, final double minCount) {
        return DbscanPositionClusterer.builder().radius(radius).minCount(minCount).build();
    }

    /**
     * Creates the synthetic clusters, in decreasing order of size.
     *
     * @return the positions of each cluster.
     * @throws AlgebraException                 if the covariance cannot be decomposed.
     * @throws InvalidCovarianceMatrixException if the covariance is not valid.
     */
    private static List<List<NEDPosition>> syntheticClusters()
            throws AlgebraException, InvalidCovarianceMatrixException {
        final var result = new ArrayList<List<NEDPosition>>();
        for (var i = 0; i < COUNTS.length; i++) {
            result.add(gaussianCluster(CENTERS.get(i), COUNTS[i], covariance(10.0, 6.0, 2.0), 100 + i));
        }
        return result;
    }

    /**
     * Places positions east of the center.
     *
     * @param offsets east offsets, in meters.
     * @return the positions.
     */
    private static List<NEDPosition> line(final double... offsets) {
        return Arrays.stream(offsets).mapToObj(east -> offset(CENTER, 0.0, east, 0.0)).toList();
    }

    /**
     * Appends the border position to a group.
     *
     * @param group  positions of a group.
     * @param border border position.
     * @return a new list.
     */
    private static List<NEDPosition> withBorder(final List<NEDPosition> group, final NEDPosition border) {
        final var result = new ArrayList<>(group);
        result.add(border);
        return result;
    }

    /**
     * Checks that a result has two clusters made of the given positions.
     *
     * @param result result of the clustering.
     * @param first  positions of one cluster.
     * @param second positions of the other one.
     * @throws NotReadyException          if an averager is not ready.
     * @throws PositionAveragingException if an average cannot be computed.
     */
    private static void assertClusters(final PositionClustering result, final List<NEDPosition> first,
                                       final List<NEDPosition> second)
            throws NotReadyException, PositionAveragingException {
        assertEquals(2, result.getClusters().size());
        for (final var positions : List.of(first, second)) {
            final var averager = PositionAverager.builder().positions(positions).build();
            averager.estimate();
            final var cluster = result.nearestCluster(averager.getAveragePosition());
            assertEquals(positions.size(), cluster.getCount());
            assertEquals(0.0, averager.getAverageEcefPosition().getPosition()
                    .distanceTo(cluster.getAverageEcefPosition().getPosition()), 1e-6);
        }
    }

    /**
     * Checks that a summary is exactly the one of an averager over some positions, in the same order.
     *
     * @param cluster   summary.
     * @param positions positions of the summary.
     * @param method    averaging method.
     * @throws NotReadyException          if the averager is not ready.
     * @throws PositionAveragingException if the average cannot be computed.
     */
    private static void assertSummary(final PositionCluster cluster, final List<NEDPosition> positions,
                                      final PositionAveragingMethod method)
            throws NotReadyException, PositionAveragingException {
        final var averager = PositionAverager.builder().positions(positions).method(method).build();
        averager.estimate();

        assertTrue(cluster.isExact());
        assertEquals(positions.size(), cluster.getCount());
        assertEquals(positions.size(), cluster.getSumOfWeights());
        assertEquals(averager.getAveragePosition(), cluster.getAveragePosition());
        assertEquals(averager.getAverageEcefPosition(), cluster.getAverageEcefPosition());
        assertEquals(averager.getCovariance(), cluster.getCovariance());
        assertEquals(averager.getAverageCovariance(), cluster.getAverageCovariance());
        assertEquals(averager.getMeanResultantLength(), cluster.getMeanResultantLength());

        final var min = new double[]{Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE};
        final var max = new double[]{-Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
        final var ecefPosition = new ECEFPosition();
        for (final var position : positions) {
            NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecefPosition);
            final var coordinates = ecefPosition.asArray();
            for (var i = 0; i < coordinates.length; i++) {
                min[i] = Math.min(min[i], coordinates[i]);
                max[i] = Math.max(max[i], coordinates[i]);
            }
        }
        assertArrayEquals(min, cluster.getMinEcefBound().asArray(), 1e-6);
        assertArrayEquals(max, cluster.getMaxEcefBound().asArray(), 1e-6);
    }
}
