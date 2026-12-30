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
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.averaging.PositionAccumulator;
import com.irurueta.navigation.averaging.PositionAverager;
import com.irurueta.navigation.averaging.PositionAveragingException;
import com.irurueta.navigation.averaging.PositionAveragingMethod;
import com.irurueta.navigation.averaging.WeightedPosition;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.geodesic.Geodesic;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;

/**
 * Groups positions held in memory into clusters with DBSCAN (Ester, Kriegel, Sander and Xu, 1996), measuring the
 * density around each position.
 *
 * <p>
 * The algorithm is that of Section 4, based on the density notion of clusters of Section 3 of the paper. The two
 * parameters are the radius of the neighbourhood of a position (Eps), in meters, and the minimum count (MinPts), which
 * is compared with a sum of weights instead of a number of positions, and therefore with the number of positions when
 * no weights are given. The neighbourhood is the Eps-neighborhood of Definition 1. Each position is then one of:
 * <ul>
 *     <li>a <b>core</b> position, when the sum of the weights of the positions within the radius of it, itself and
 *     those at exactly the radius included, is at least the minimum count. Core positions within the radius of each
 *     other belong to the same cluster. This is the core point condition of Definition 2.</li>
 *     <li>a <b>border</b> position, when it is not a core position but it is within the radius of one. It joins that
 *     cluster.</li>
 *     <li><b>noise</b>, otherwise (Definition 6).</li>
 * </ul>
 * A cluster (Definition 5) is made of the positions density-reachable (Definition 3) from one of its core positions, so
 * its positions are density-connected (Definition 4). Positions are visited in the order they are given. A border
 * position within the radius of core positions of two clusters joins the first of them that is found (Section 4.1), and
 * this is the only way the result depends on the input order (apart from rounding, when a sum of fractional weights is
 * equal to the minimum count). Positions of zero weight are dropped: they are not counted and they do not connect other
 * positions.
 *
 * <p>
 * Distances are straight lines between ECEF coordinates (chords), so differences of height take part in them. A chord
 * is shorter than the distance along the surface by about d<sup>3</sup> / (24 R<sup>2</sup>), where R is the radius of
 * the Earth: about 1 micrometer at 1 km and 1 millimeter at 10 km.
 *
 * <p>
 * The average and covariances of each cluster, and of all positions, are <b>exact</b>
 * ({@link PositionCluster#isExact()}), within rounding error, or iteratively to the tolerance for the {@code GEODESIC}
 * method, and with the limit near the polar axis described in {@link PositionCluster}: they are computed by a
 * {@link PositionAverager} from the positions themselves,
 * with the averaging method, ellipsoid and covariance normalization of this clusterer, and its default tolerance and
 * number of iterations. If it cannot compute an average (undefined mean or no convergence) that summary has an
 * undefined average, and the clustering does not fail. The bounds of a summary are those of the box, aligned with the
 * ECEF axes, of its positions.
 *
 * <p>
 * The result can differ from the one of a clustering on a grid of cells with the same parameters, because a grid
 * quantizes space: it has no border positions, its clusters follow the layout of the cells and it joins clusters closer
 * than one cell.
 *
 * <p>
 * All positions, their ECEF points and a k-d tree of them ({@link KDTree3D}, a plain scan being used for fewer than 3
 * positions) are kept in memory while clustering, which takes about 300 bytes per position (about 300 MB for a million
 * positions), so it is meant for up to about one million positions on an ordinary heap. One query of the tree is made
 * per position and its cost grows with the number of positions within the radius, so time grows with the square of the
 * number of positions when the radius covers most of them. Beyond that, use a clustering on a grid of cells, which
 * reads the positions without storing them.
 *
 * <p>
 * Instances are not thread safe.
 *
 * <p>
 * Reference: M. Ester, H.-P. Kriegel, J. Sander and X. Xu, "A Density-Based Algorithm for Discovering Clusters in Large
 * Spatial Databases with Noise", <i>Proceedings of the 2nd International Conference on Knowledge Discovery and Data
 * Mining (KDD-96)</i>, pp. 226-231, 1996.
 */
public final class DbscanPositionClusterer implements PositionClusterer {

    /**
     * Default radius of the neighbourhood of a position, in meters.
     */
    public static final double DEFAULT_RADIUS = 100.0;

    /**
     * Default minimum sum of weights of the neighbourhood of a core position.
     */
    public static final double DEFAULT_MIN_COUNT = 10.0;

    /**
     * Default averaging method of the summaries.
     */
    public static final PositionAveragingMethod DEFAULT_AVERAGING_METHOD = PositionAveragingMethod.GEODESIC;

    /**
     * Label of a position that has not been visited.
     */
    private static final int UNVISITED = -2;

    /**
     * Label of a position that belongs to no cluster.
     */
    private static final int NOISE = -1;

    /**
     * Radius of the neighbourhood, in meters.
     */
    private double radius;

    /**
     * Minimum sum of weights of the neighbourhood of a core position.
     */
    private double minCount;

    /**
     * Averaging method of the summaries.
     */
    private PositionAveragingMethod averagingMethod;

    /**
     * Ellipsoid used to compute the summaries.
     */
    private Geodesic geodesic;

    /**
     * Indicates whether the unbiased normalization is used in covariances.
     */
    private boolean unbiasedCovariance;

    /**
     * Constructor. Sets the default settings: {@link #DEFAULT_RADIUS}, {@link #DEFAULT_MIN_COUNT},
     * {@link #DEFAULT_AVERAGING_METHOD}, the WGS84 ellipsoid and unbiased covariances.
     */
    public DbscanPositionClusterer() {
        radius = DEFAULT_RADIUS;
        minCount = DEFAULT_MIN_COUNT;
        averagingMethod = DEFAULT_AVERAGING_METHOD;
        geodesic = Geodesic.WGS84;
        unbiasedCovariance = true;
    }

    /**
     * Creates a builder of DBSCAN position clusterers.
     *
     * @return a new builder.
     */
    public static Builder builder() {
        return new Builder();
    }

    /**
     * Gets the radius of the neighbourhood of a position.
     *
     * @return the radius in meters.
     */
    public double getRadius() {
        return radius;
    }

    /**
     * Sets the radius of the neighbourhood of a position (Eps). Section 4.2 of Ester et al. (1996) discusses how to
     * determine it, together with the minimum count.
     *
     * @param radius radius in meters.
     * @throws IllegalArgumentException if the radius is not finite and positive.
     */
    public void setRadius(final double radius) {
        ClusteringUtils.checkFiniteAndPositive(radius, "radius must be finite and positive");
        this.radius = radius;
    }

    /**
     * Gets the minimum sum of weights of the neighbourhood of a core position.
     *
     * @return the minimum count.
     */
    public double getMinCount() {
        return minCount;
    }

    /**
     * Sets the minimum sum of weights of the neighbourhood of a core position, itself included. It is the minimum
     * number of positions when no weights are given. It plays the role of MinPts (Ester et al. 1996, Section 4.2).
     *
     * @param minCount minimum count.
     * @throws IllegalArgumentException if the value is not finite and positive.
     */
    public void setMinCount(final double minCount) {
        ClusteringUtils.checkFiniteAndPositive(minCount, "minimum count must be finite and positive");
        this.minCount = minCount;
    }

    /**
     * Gets the averaging method of the summaries.
     *
     * @return the averaging method.
     */
    public PositionAveragingMethod getAveragingMethod() {
        return averagingMethod;
    }

    /**
     * Sets the averaging method of the summaries.
     *
     * @param averagingMethod averaging method.
     * @throws IllegalArgumentException if the method is null.
     */
    public void setAveragingMethod(final PositionAveragingMethod averagingMethod) {
        if (averagingMethod == null) {
            throw new IllegalArgumentException("averagingMethod cannot be null");
        }
        this.averagingMethod = averagingMethod;
    }

    /**
     * Gets the ellipsoid used to compute the summaries.
     *
     * @return the geodesic of the ellipsoid.
     */
    public Geodesic getGeodesic() {
        return geodesic;
    }

    /**
     * Sets the ellipsoid used to compute the summaries. Distances between positions are not affected: they are computed
     * from ECEF coordinates of the WGS84 ellipsoid.
     *
     * @param geodesic geodesic of the ellipsoid.
     * @throws IllegalArgumentException if the geodesic is null.
     */
    public void setGeodesic(final Geodesic geodesic) {
        if (geodesic == null) {
            throw new IllegalArgumentException("geodesic cannot be null");
        }
        this.geodesic = geodesic;
    }

    /**
     * Indicates whether the unbiased normalization is used in covariances.
     *
     * @return true if unbiased, false if population covariances are computed.
     */
    public boolean isUnbiasedCovariance() {
        return unbiasedCovariance;
    }

    /**
     * Sets whether the unbiased normalization is used in covariances.
     *
     * @param unbiasedCovariance true for unbiased, false for population covariances.
     */
    public void setUnbiasedCovariance(final boolean unbiasedCovariance) {
        this.unbiasedCovariance = unbiasedCovariance;
    }

    /**
     * {@inheritDoc}
     *
     * <p>
     * The iterable is read once.
     */
    @Override
    public PositionClustering cluster(final Iterable<NEDPosition> positions) throws PositionClusteringException {
        ClusteringUtils.checkPositions(positions);
        return clusterWeighted(ClusteringUtils.unitWeighted(positions));
    }

    /**
     * {@inheritDoc}
     *
     * <p>
     * The iterable is read once.
     */
    @Override
    public PositionClustering clusterWeighted(final Iterable<WeightedPosition> positions)
            throws PositionClusteringException {
        ClusteringUtils.checkPositions(positions);
        // copies of the positions of non-zero weight and their ECEF points, with the same indices
        final var samples = new ArrayList<WeightedPosition>();
        final var points = new ArrayList<Point3D>();
        final var all = new PositionAccumulator();
        final var ecefPosition = new ECEFPosition();
        for (final var sample : positions) {
            if (sample == null) {
                throw new IllegalArgumentException("positions cannot contain null elements");
            }
            // the accumulator validates the position and the weight, and ignores zero weights
            all.add(sample.position(), sample.weight());
            if (sample.weight() > 0.0) {
                final var position = new NEDPosition(sample.position());
                samples.add(new WeightedPosition(position, sample.weight()));
                NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecefPosition);
                points.add(ecefPosition.getPosition());
            }
        }

        if (samples.isEmpty()) {
            return new PositionClustering(List.of(), 0, 0.0, null);
        }

        final var labels = new int[samples.size()];
        final var clusterCount = label(samples, points, labels);

        final var members = new ArrayList<List<WeightedPosition>>(clusterCount);
        final var memberPoints = new ArrayList<List<Point3D>>(clusterCount);
        for (var i = 0; i < clusterCount; i++) {
            members.add(new ArrayList<>());
            memberPoints.add(new ArrayList<>());
        }
        var noiseCount = 0L;
        var noiseSumOfWeights = 0.0;
        for (var i = 0; i < labels.length; i++) {
            if (labels[i] == NOISE) {
                noiseCount++;
                noiseSumOfWeights += samples.get(i).weight();
            } else {
                members.get(labels[i]).add(samples.get(i));
                memberPoints.get(labels[i]).add(points.get(i));
            }
        }

        final var clusters = new ArrayList<PositionCluster>(clusterCount);
        for (var i = 0; i < clusterCount; i++) {
            final var accumulator = new PositionAccumulator();
            for (final var sample : members.get(i)) {
                accumulator.add(sample.position(), sample.weight());
            }
            clusters.add(summarize(members.get(i), memberPoints.get(i), accumulator));
        }

        return new PositionClustering(clusters, noiseCount, noiseSumOfWeights, summarize(samples, points, all));
    }

    /**
     * Assigns each position to a cluster or to the noise, following Section 4.1 of Ester et al. (1996). A cluster is
     * expanded from a core position with all the positions density-reachable from it (Definition 3), which gives the
     * cluster of Definition 5 (Lemmas 1 and 2), except for border positions shared with an earlier cluster.
     *
     * @param samples positions and their weights.
     * @param points  ECEF points of the positions.
     * @param labels  where the index of the cluster of each position, or {@link #NOISE}, is stored.
     * @return the number of clusters.
     */
    private int label(final List<WeightedPosition> samples, final List<Point3D> points, final int[] labels) {
        final var size = points.size();
        final var tree = size >= KDTree.MIN_PTS ? new KDTree3D(points) : null;
        final var neighbours = new int[size];
        // each position is queued at most once: when it leaves the unvisited state
        final var queue = new int[size];

        Arrays.fill(labels, UNVISITED);
        var clusterCount = 0;
        for (var i = 0; i < size; i++) {
            if (labels[i] != UNVISITED) {
                continue;
            }
            labels[i] = NOISE;
            queue[0] = i;
            var head = 0;
            var tail = 1;
            while (head < tail) {
                final var current = queue[head++];
                final var found = locateNeighbours(tree, points, current, neighbours);
                if (!isCore(samples, neighbours, found)) {
                    continue;
                }
                // only the first position of the queue can still be unassigned: it starts a new cluster
                if (labels[current] == NOISE) {
                    labels[current] = clusterCount++;
                }
                final var cluster = labels[current];
                for (var j = 0; j < found; j++) {
                    final var neighbour = neighbours[j];
                    if (labels[neighbour] == UNVISITED) {
                        labels[neighbour] = cluster;
                        queue[tail++] = neighbour;
                    } else if (labels[neighbour] == NOISE) {
                        // already known not to be a core position, so it is a border one
                        labels[neighbour] = cluster;
                    }
                }
            }
        }
        return clusterCount;
    }

    /**
     * Finds the positions within the radius of a position, itself included: its Eps-neighborhood (Ester et al. 1996,
     * Definition 1).
     *
     * @param tree       index of the points, or null if there are too few of them to build it.
     * @param points     ECEF points of the positions.
     * @param index      index of the position.
     * @param neighbours where the indices of the positions found are stored.
     * @return the number of positions found.
     */
    private int locateNeighbours(final KDTree3D tree, final List<Point3D> points, final int index,
                                 final int[] neighbours) {
        final var point = points.get(index);
        if (tree != null) {
            return tree.locateNear(point, radius, neighbours, neighbours.length);
        }

        var found = 0;
        for (var i = 0; i < points.size(); i++) {
            if (points.get(i).distanceTo(point) <= radius) {
                neighbours[found++] = i;
            }
        }
        return found;
    }

    /**
     * Indicates whether the neighbourhood of a position makes it a core one: the core point condition of Ester et al.
     * (1996), Definition 2, with the sum of weights in place of the number of positions.
     *
     * @param samples    positions and their weights.
     * @param neighbours indices of the positions of the neighbourhood.
     * @param found      number of positions of the neighbourhood.
     * @return true if the sum of their weights reaches the minimum count.
     */
    private boolean isCore(final List<WeightedPosition> samples, final int[] neighbours, final int found) {
        var sum = 0.0;
        for (var i = 0; i < found; i++) {
            sum += samples.get(neighbours[i]).weight();
        }
        return sum >= minCount;
    }

    /**
     * Computes the exact summary of a set of positions, as described in this class.
     *
     * @param samples     positions and their weights, which are not copied.
     * @param points      ECEF points of the positions.
     * @param accumulator accumulation of the same positions.
     * @return the summary.
     * @throws PositionClusteringException if the averager is not ready.
     */
    private PositionCluster summarize(final List<WeightedPosition> samples, final List<Point3D> points,
                                      final PositionAccumulator accumulator) throws PositionClusteringException {
        var minX = Double.POSITIVE_INFINITY;
        var minY = Double.POSITIVE_INFINITY;
        var minZ = Double.POSITIVE_INFINITY;
        var maxX = Double.NEGATIVE_INFINITY;
        var maxY = Double.NEGATIVE_INFINITY;
        var maxZ = Double.NEGATIVE_INFINITY;
        for (final var point : points) {
            minX = Math.min(minX, point.getInhomX());
            minY = Math.min(minY, point.getInhomY());
            minZ = Math.min(minZ, point.getInhomZ());
            maxX = Math.max(maxX, point.getInhomX());
            maxY = Math.max(maxY, point.getInhomY());
            maxZ = Math.max(maxZ, point.getInhomZ());
        }

        final var averager = new PositionAverager();
        averager.setWeightedPositionSource(samples);
        averager.setMethod(averagingMethod);
        averager.setGeodesic(geodesic);
        averager.setUnbiasedCovariance(unbiasedCovariance);
        try {
            averager.estimate();
        } catch (final PositionAveragingException e) {
            // an undefined average is a valid result of a clustering: the averager is left without results
        } catch (final NotReadyException e) {
            throw new PositionClusteringException(e);
        }

        return PositionCluster.fromAverager(averager, accumulator, new ECEFPosition(minX, minY, minZ),
                new ECEFPosition(maxX, maxY, maxZ));
    }

    /**
     * Builder of {@link DbscanPositionClusterer} instances. Its methods only store values, which are validated and set
     * into the built instance by {@link #build()}, so the order of the calls does not matter.
     */
    public static final class Builder {

        /**
         * Sets the radius, or null if not provided.
         */
        private Consumer<DbscanPositionClusterer> radius;

        /**
         * Sets the minimum count, or null if not provided.
         */
        private Consumer<DbscanPositionClusterer> minCount;

        /**
         * Sets the averaging method, or null if not provided.
         */
        private Consumer<DbscanPositionClusterer> averagingMethod;

        /**
         * Sets the geodesic, or null if not provided.
         */
        private Consumer<DbscanPositionClusterer> geodesic;

        /**
         * Sets the covariance normalization, or null if not provided.
         */
        private Consumer<DbscanPositionClusterer> unbiasedCovariance;

        /**
         * Constructor.
         */
        private Builder() {
        }

        /**
         * Sets the radius of the neighbourhood of a position.
         *
         * @param radius radius in meters.
         * @return this builder.
         * @see DbscanPositionClusterer#setRadius(double)
         */
        public Builder radius(final double radius) {
            this.radius = clusterer -> clusterer.setRadius(radius);
            return this;
        }

        /**
         * Sets the minimum sum of weights of the neighbourhood of a core position.
         *
         * @param minCount minimum count.
         * @return this builder.
         * @see DbscanPositionClusterer#setMinCount(double)
         */
        public Builder minCount(final double minCount) {
            this.minCount = clusterer -> clusterer.setMinCount(minCount);
            return this;
        }

        /**
         * Sets the averaging method of the summaries.
         *
         * @param averagingMethod averaging method.
         * @return this builder.
         * @see DbscanPositionClusterer#setAveragingMethod(PositionAveragingMethod)
         */
        public Builder averagingMethod(final PositionAveragingMethod averagingMethod) {
            this.averagingMethod = clusterer -> clusterer.setAveragingMethod(averagingMethod);
            return this;
        }

        /**
         * Sets the ellipsoid used to compute the summaries.
         *
         * @param geodesic geodesic of the ellipsoid.
         * @return this builder.
         * @see DbscanPositionClusterer#setGeodesic(Geodesic)
         */
        public Builder geodesic(final Geodesic geodesic) {
            this.geodesic = clusterer -> clusterer.setGeodesic(geodesic);
            return this;
        }

        /**
         * Sets whether the unbiased normalization is used in covariances.
         *
         * @param unbiasedCovariance true for unbiased, false for population covariances.
         * @return this builder.
         * @see DbscanPositionClusterer#setUnbiasedCovariance(boolean)
         */
        public Builder unbiasedCovariance(final boolean unbiasedCovariance) {
            this.unbiasedCovariance = clusterer -> clusterer.setUnbiasedCovariance(unbiasedCovariance);
            return this;
        }

        /**
         * Builds a clusterer with the provided values.
         *
         * @return a new clusterer.
         * @throws IllegalArgumentException if any provided value is not valid.
         */
        public DbscanPositionClusterer build() {
            final var result = new DbscanPositionClusterer();
            apply(radius, result);
            apply(minCount, result);
            apply(averagingMethod, result);
            apply(geodesic, result);
            apply(unbiasedCovariance, result);
            return result;
        }

        /**
         * Applies a stored value, if it was provided.
         *
         * @param setter    setter of the value, or null.
         * @param clusterer clusterer being built.
         */
        private static void apply(final Consumer<DbscanPositionClusterer> setter,
                                  final DbscanPositionClusterer clusterer) {
            if (setter != null) {
                setter.accept(clusterer);
            }
        }
    }
}
