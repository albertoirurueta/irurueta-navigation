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

import com.irurueta.geometry.KDTree;
import com.irurueta.geometry.KDTree3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;

import java.util.Comparator;
import java.util.List;

/**
 * Result of grouping positions into clusters: the clusters, the noise (positions belonging to no cluster) and a summary
 * of all positions.
 *
 * <p>
 * Clusters are sorted by number of positions, largest first. Ties are sorted by sum of weights, largest first, then by
 * the x, y and z ECEF coordinates of the average position, smallest first, with undefined averages last, and finally by
 * their bounds, so that the order does not depend on the order in which the clusters were found.
 *
 * <p>
 * The number of clusters and the noise follow exactly the algorithm of the clusterer. The average positions and
 * covariances of the summaries are exact or approximate as indicated by {@link PositionCluster#isExact()}, with the
 * accuracy described in {@link PositionCluster}.
 *
 * <p>
 * Instances are immutable.
 */
public final class PositionClustering {

    /**
     * Order of positions by their ECEF x, y and z coordinates.
     */
    private static final Comparator<ECEFPosition> POSITION_ORDER = Comparator.comparingDouble(ECEFPosition::getX)
            .thenComparingDouble(ECEFPosition::getY).thenComparingDouble(ECEFPosition::getZ);

    /**
     * Order of the clusters.
     */
    private static final Comparator<PositionCluster> CLUSTER_ORDER = Comparator
            .comparingLong(PositionCluster::getCount).reversed()
            .thenComparing(Comparator.comparingDouble(PositionCluster::getSumOfWeights).reversed())
            .thenComparing(PositionCluster::getAverageEcefPosition, Comparator.nullsLast(POSITION_ORDER))
            .thenComparing(PositionCluster::getMinEcefBound, POSITION_ORDER)
            .thenComparing(PositionCluster::getMaxEcefBound, POSITION_ORDER);

    /**
     * Sorted and unmodifiable clusters.
     */
    private final List<PositionCluster> clusters;

    /**
     * Number of noise positions.
     */
    private final long noiseCount;

    /**
     * Sum of the weights of the noise positions.
     */
    private final double noiseSumOfWeights;

    /**
     * Summary of all positions, or null if there are none.
     */
    private final PositionCluster global;

    /**
     * Clusters whose average is defined.
     */
    private final List<PositionCluster> definedClusters;

    /**
     * ECEF average positions of {@link #definedClusters}, in the same order.
     */
    private final List<Point3D> means;

    /**
     * Index of {@link #means}, or null if there are too few of them to build it.
     */
    private final KDTree3D tree;

    /**
     * Constructor.
     *
     * @param clusters          clusters, in any order. The list is copied.
     * @param noiseCount        number of positions of non-zero weight belonging to no cluster.
     * @param noiseSumOfWeights sum of the weights of the noise positions.
     * @param global            summary of all positions, or null if there are none.
     */
    PositionClustering(final List<PositionCluster> clusters, final long noiseCount, final double noiseSumOfWeights,
                       final PositionCluster global) {
        this.clusters = clusters.stream().sorted(CLUSTER_ORDER).toList();
        this.noiseCount = noiseCount;
        this.noiseSumOfWeights = noiseSumOfWeights;
        this.global = global;

        definedClusters = this.clusters.stream().filter(PositionCluster::isAverageDefined).toList();
        means = definedClusters.stream().map(cluster -> cluster.getAverageEcefPosition().getPosition()).toList();
        tree = means.size() >= KDTree.MIN_PTS ? new KDTree3D(means) : null;
    }

    /**
     * Gets the clusters, sorted as described in this class. The accuracy of their summaries is that given by
     * {@link PositionCluster}.
     *
     * @return an unmodifiable list, which is empty if no cluster was found.
     */
    public List<PositionCluster> getClusters() {
        return clusters;
    }

    /**
     * Gets the number of positions of non-zero weight that belong to no cluster. It is exact.
     *
     * @return the number of noise positions.
     */
    public long getNoiseCount() {
        return noiseCount;
    }

    /**
     * Gets the sum of the weights of the positions that belong to no cluster. It is exact, within rounding error.
     *
     * @return the sum of weights of the noise.
     */
    public double getNoiseSumOfWeights() {
        return noiseSumOfWeights;
    }

    /**
     * Gets the summary of all positions, both those in clusters and the noise. Its average and
     * covariances are exact or approximate as indicated by {@link PositionCluster#isExact()}.
     *
     * @return the summary, or null if there are no positions of non-zero weight.
     */
    public PositionCluster getGlobal() {
        return global;
    }

    /**
     * Gets the cluster whose average position is nearest to a position. Distances are straight lines between ECEF
     * coordinates (chords), so the height of the positions takes part in them. Clusters whose average is undefined are
     * not considered. The search is exact, within rounding error, for the average positions of the clusters, which may
     * themselves be approximate, as described in {@link PositionCluster}.
     *
     * @param position position, with latitude and longitude expressed in radians and height in meters.
     * @return the nearest cluster, or null if there is no cluster with a defined average.
     * @throws IllegalArgumentException if the position is null, a coordinate is not finite or the latitude is outside
     *                                  [-PI/2, PI/2].
     */
    public PositionCluster nearestCluster(final NEDPosition position) {
        if (position == null || !Double.isFinite(position.getLatitude())
                || !Double.isFinite(position.getLongitude()) || !Double.isFinite(position.getHeight())
                || Math.abs(position.getLatitude()) > Math.PI / 2.0) {
            throw new IllegalArgumentException(
                    "position must have finite coordinates and a latitude within [-PI/2, PI/2]");
        }
        final var ecefPosition = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecefPosition);
        return nearestCluster(ecefPosition);
    }

    /**
     * Gets the cluster whose average position is nearest to a position expressed in ECEF coordinates, as described in
     * {@link #nearestCluster(NEDPosition)}.
     *
     * @param position ECEF position, in meters.
     * @return the nearest cluster, or null if there is no cluster with a defined average.
     * @throws IllegalArgumentException if the position is null or its distance to the center of the Earth is not
     *                                  finite.
     */
    public PositionCluster nearestCluster(final ECEFPosition position) {
        if (position == null || !Double.isFinite(position.getNorm())) {
            throw new IllegalArgumentException("position must have finite coordinates");
        }
        final var point = position.getPosition();
        if (tree != null) {
            return definedClusters.get(tree.nearestIndex(point));
        }

        PositionCluster result = null;
        var minDistance = Double.POSITIVE_INFINITY;
        for (var i = 0; i < means.size(); i++) {
            final var distance = means.get(i).distanceTo(point);
            if (distance < minDistance) {
                minDistance = distance;
                result = definedClusters.get(i);
            }
        }
        return result;
    }
}
