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

import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.averaging.PositionAccumulator;
import com.irurueta.navigation.averaging.PositionAverager;
import com.irurueta.navigation.averaging.PositionAveragingException;
import com.irurueta.navigation.averaging.PositionAveragingMethod;
import com.irurueta.navigation.averaging.WeightedPosition;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.NoSuchElementException;
import java.util.Objects;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Predicate;
import java.util.stream.Stream;

/**
 * Groups positions into clusters in one pass and without storing them, using a grid of cubic cells in ECEF coordinates.
 * Its memory depends on the volume occupied by the positions, not on their number.
 *
 * <p>
 * <b>Algorithm.</b> This is a design of this library, which takes from DBSCAN the idea of clusters as connected
 * regions of high density (Ester et al. 1996, Section 3), and applies it to the cells of a grid instead of to the
 * positions:
 * <ol>
 *     <li>
 *         <b>Accumulate.</b> Each position goes to the cell {@code (floor(x / c), floor(y / c), floor(z / c))} of its
 *         ECEF coordinates, where {@code c} is the cell size. Each occupied cell keeps a {@link PositionAccumulator}.
 *         Cubes in ECEF have the same size everywhere and have no singularity at the poles or at the &plusmn;180&deg;
 *         meridian.
 *     </li>
 *     <li>
 *         <b>Keep dense cells.</b> A cell is dense when its sum of weights plus that of its 26 neighbours reaches the
 *         minimum count, so that a cluster straddling cell borders is not missed. Only occupied cells can be dense.
 *     </li>
 *     <li>
 *         <b>Join neighbours.</b> Dense cells that touch (26-neighbourhood) belong to the same cluster.
 *     </li>
 *     <li>
 *         <b>Summarize.</b> The accumulators of the cells of a cluster are merged. The positions of the other cells are
 *         the noise, and the merge of every cell is the global summary.
 *     </li>
 * </ol>
 *
 * <p>
 * <b>Choosing the parameters.</b> The cell size is the scale, in meters, at which two positions count as "together". It
 * should be several times larger than the errors of the positions (including the vertical ones, since cells are cubes),
 * and smaller than the separation of the clusters to be told apart. The minimum count is the sum of weights (the number
 * of positions when no weights are given) that a block of 3x3x3 cells must hold: it should be above what the noise puts
 * in such a block, and below what a cluster does.
 *
 * <p>
 * <b>Memory.</b> Each occupied cell takes about 300 bytes, so a million cells take about 300 MB, plus some more while
 * {@link #cluster()} runs. The number of occupied cells is at most the number of positions. For positions spread over a
 * surface of area {@code A} it is of the order of {@code A / c^2}: an area of 10 km x 10 km fully covered gives about a
 * million cells of 10 m, or ten thousand of 100 m. {@link #setMaxCells(int)} makes the clusterer fail instead of
 * exhausting the memory.
 *
 * <p>
 * <b>Known limits.</b> Nothing smaller than a cell can be told apart, the shape of clusters follows the layout of the
 * cells, and two clusters closer than one cell are joined. Positions in cells that are not dense are noise, also when
 * they are next to a cluster. {@link DbscanPositionClusterer} has none of these limits, but it needs all positions in
 * memory, and the two can give different clusters for the same data.
 *
 * <p>
 * <b>Accuracy.</b> The clusters and their number of positions, sum of weights and bounds are exactly those of the
 * algorithm above, within rounding error. The average and covariance of each cluster and of the global summary are the
 * <b>approximate</b> one-pass surface results of {@link PositionAccumulator}, with the accuracy described there, unless
 * {@link #setExactRefinement(boolean)} is enabled. Close to the polar axis, but not on it (within about 1 m of it), the
 * conversion of the centroid from ECEF coordinates can add a horizontal error of about 15 cm near the surface of the
 * Earth, and more at larger heights, to that average position (see
 * {@link com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter}); about 9 mm was measured in the tests
 * of this class with clusters at the poles.
 *
 * <p>
 * <b>Exact refinement.</b> It applies to {@link #cluster(Iterable)} and {@link #clusterWeighted(Iterable)} only, since
 * positions added one by one cannot be read again. After the clustering pass, the source is read again once per pass of
 * a {@link PositionAverager} per cluster, and once more for the global summary, which gives exact results with the
 * method of {@link #setRefinementMethod(PositionAveragingMethod)} (within rounding error, or iteratively to the default
 * tolerance of the averager for the {@code GEODESIC} method, and with the limit near the polar axis described in
 * {@link PositionCluster}). That is {@code (clusters + 1) x passes} readings,
 * where passes are those of {@link PositionAverager#getPasses()}, which can be expensive for many clusters.
 *
 * <p>
 * Results do not depend on the order of the positions, apart from rounding errors. The cell size cannot be changed
 * while there are accumulated positions. This class is not thread safe.
 *
 * <p>
 * This is implemented here because the dependencies do not provide any clustering of points.
 *
 * <p>
 * <b>Source:</b> M. Ester, H.-P. Kriegel, J. Sander and X. Xu, "A Density-Based Algorithm for Discovering Clusters in
 * Large Spatial Databases with Noise", <i>Proceedings of the 2nd International Conference on Knowledge Discovery and
 * Data Mining (KDD-96)</i>, pp. 226-231, 1996.
 */
public final class GridPositionClusterer implements PositionClusterer {

    /**
     * Default side of the cells, in meters.
     */
    public static final double DEFAULT_CELL_SIZE = 100.0;

    /**
     * Default sum of weights that the neighbourhood of a cell must reach for the cell to be dense.
     */
    public static final double DEFAULT_MIN_COUNT = 10.0;

    /**
     * Default maximum number of occupied cells, which means no limit.
     */
    public static final int DEFAULT_MAX_CELLS = Integer.MAX_VALUE;

    /**
     * Default method of the exact refinement.
     */
    public static final PositionAveragingMethod DEFAULT_REFINEMENT_METHOD = PositionAveragingMethod.GEODESIC;

    /**
     * Occupied cells and their accumulators.
     */
    private final Map<CellKey, PositionAccumulator> cells = new HashMap<>();

    /**
     * Side of the cells, in meters.
     */
    private double cellSize;

    /**
     * Sum of weights that the neighbourhood of a cell must reach for the cell to be dense.
     */
    private double minCount;

    /**
     * Maximum number of occupied cells.
     */
    private int maxCells;

    /**
     * Indicates whether the unbiased normalization is used in covariances.
     */
    private boolean unbiasedCovariance;

    /**
     * Indicates whether results are refined with a second reading of the source.
     */
    private boolean exactRefinement;

    /**
     * Method of the exact refinement.
     */
    private PositionAveragingMethod refinementMethod;

    /**
     * Constructor. Sets the default settings: {@link #DEFAULT_CELL_SIZE}, {@link #DEFAULT_MIN_COUNT},
     * {@link #DEFAULT_MAX_CELLS}, unbiased covariances, no exact refinement and {@link #DEFAULT_REFINEMENT_METHOD}.
     */
    public GridPositionClusterer() {
        cellSize = DEFAULT_CELL_SIZE;
        minCount = DEFAULT_MIN_COUNT;
        maxCells = DEFAULT_MAX_CELLS;
        unbiasedCovariance = true;
        refinementMethod = DEFAULT_REFINEMENT_METHOD;
    }

    /**
     * Creates a builder of grid clusterers.
     *
     * @return a new builder.
     */
    public static Builder builder() {
        return new Builder();
    }

    /**
     * Gets the side of the cells.
     *
     * @return the cell size, in meters.
     */
    public double getCellSize() {
        return cellSize;
    }

    /**
     * Sets the side of the cells.
     *
     * @param cellSize cell size, in meters.
     * @throws IllegalArgumentException if the value is not finite and positive.
     * @throws IllegalStateException    if there are accumulated positions, which were assigned to cells of the current
     *                                  size. See {@link #reset()}.
     */
    public void setCellSize(final double cellSize) {
        ClusteringUtils.checkFiniteAndPositive(cellSize, "cell size must be finite and positive");
        if (!cells.isEmpty()) {
            throw new IllegalStateException("cell size cannot be changed while there are accumulated positions");
        }
        this.cellSize = cellSize;
    }

    /**
     * Gets the sum of weights that the neighbourhood of a cell must reach for the cell to be dense.
     *
     * @return the minimum count.
     */
    public double getMinCount() {
        return minCount;
    }

    /**
     * Sets the sum of weights (the number of positions when no weights are given) that a cell and its 26 neighbours
     * must reach for the cell to be dense.
     *
     * @param minCount minimum count.
     * @throws IllegalArgumentException if the value is not finite and positive.
     */
    public void setMinCount(final double minCount) {
        ClusteringUtils.checkFiniteAndPositive(minCount, "minimum count must be finite and positive");
        this.minCount = minCount;
    }

    /**
     * Gets the maximum number of occupied cells.
     *
     * @return the maximum number of cells, {@link Integer#MAX_VALUE} if there is no limit.
     */
    public int getMaxCells() {
        return maxCells;
    }

    /**
     * Sets the maximum number of occupied cells, which bounds the memory used. It is checked when a position needs a
     * new cell.
     *
     * @param maxCells maximum number of cells.
     * @throws IllegalArgumentException if the value is not positive.
     */
    public void setMaxCells(final int maxCells) {
        if (maxCells <= 0) {
            throw new IllegalArgumentException("maximum number of cells must be positive");
        }
        this.maxCells = maxCells;
    }

    /**
     * Indicates whether covariances use the unbiased normalization.
     *
     * @return true for the unbiased normalization, false for the population one.
     */
    public boolean isUnbiasedCovariance() {
        return unbiasedCovariance;
    }

    /**
     * Sets whether covariances use the unbiased normalization or the population one, as described in
     * {@link PositionAccumulator#setUnbiasedCovariance(boolean)}. It is applied when clustering.
     *
     * @param unbiasedCovariance true for the unbiased normalization, false for the population one.
     */
    public void setUnbiasedCovariance(final boolean unbiasedCovariance) {
        this.unbiasedCovariance = unbiasedCovariance;
    }

    /**
     * Indicates whether results are refined with further readings of the source.
     *
     * @return true if the exact refinement is enabled.
     */
    public boolean isExactRefinement() {
        return exactRefinement;
    }

    /**
     * Sets whether {@link #cluster(Iterable)} and {@link #clusterWeighted(Iterable)} read the source again to compute
     * the exact average and covariance of each cluster and of the global summary, as described in this class.
     *
     * @param exactRefinement true to enable the exact refinement.
     */
    public void setExactRefinement(final boolean exactRefinement) {
        this.exactRefinement = exactRefinement;
    }

    /**
     * Gets the method of the exact refinement.
     *
     * @return the averaging method.
     */
    public PositionAveragingMethod getRefinementMethod() {
        return refinementMethod;
    }

    /**
     * Sets the method of the exact refinement.
     *
     * @param refinementMethod averaging method.
     * @throws IllegalArgumentException if the method is null.
     */
    public void setRefinementMethod(final PositionAveragingMethod refinementMethod) {
        if (refinementMethod == null) {
            throw new IllegalArgumentException("refinement method cannot be null");
        }
        this.refinementMethod = refinementMethod;
    }

    /**
     * Adds a position with unit weight.
     *
     * @param position position, with latitude and longitude expressed in radians and height in meters. No reference to
     *                 it is kept.
     * @throws IllegalArgumentException    if the position is null, a coordinate is not finite, the latitude is outside
     *                                     [-PI/2, PI/2] or a sum of weights is no longer finite.
     * @throws PositionClusteringException if the position needs a new cell and there are already as many as allowed.
     *                                     Then nothing is added.
     */
    public void add(final NEDPosition position) throws PositionClusteringException {
        add(position, 1.0);
    }

    /**
     * Adds a weighted position. A position of zero weight is ignored.
     *
     * @param position position, with latitude and longitude expressed in radians and height in meters. No reference to
     *                 it is kept.
     * @param weight   weight of the position.
     * @throws IllegalArgumentException    if the position is null, a coordinate is not finite, the latitude is outside
     *                                     [-PI/2, PI/2], the weight is negative or not finite, or a sum of weights is
     *                                     no longer finite.
     * @throws PositionClusteringException if the position needs a new cell and there are already as many as allowed.
     *                                     Then nothing is added.
     */
    public void add(final NEDPosition position, final double weight) throws PositionClusteringException {
        checkPosition(position);
        // an invalid position gives a meaningless key, but the accumulator rejects it before anything is stored
        final var key = cellOf(position);
        final var existing = cells.get(key);
        final var accumulator = existing != null ? existing : new PositionAccumulator();
        accumulator.add(position, weight);
        if (existing == null) {
            store(key, accumulator);
        }
    }

    /**
     * Adds a position expressed in ECEF coordinates, with unit weight.
     *
     * @param position ECEF position, in meters. No reference to it is kept.
     * @throws IllegalArgumentException    if the position is null, it is within 43 km of the center of the Earth, its
     *                                     distance to it is not finite or a sum of weights is no longer finite.
     * @throws PositionClusteringException if the position needs a new cell and there are already as many as allowed.
     *                                     Then nothing is added.
     */
    public void add(final ECEFPosition position) throws PositionClusteringException {
        add(position, 1.0);
    }

    /**
     * Adds a weighted position expressed in ECEF coordinates. A position of zero weight is ignored.
     *
     * @param position ECEF position, in meters. No reference to it is kept.
     * @param weight   weight of the position.
     * @throws IllegalArgumentException    if the position is null, it is within 43 km of the center of the Earth, its
     *                                     distance to it is not finite, the weight is negative or not finite, or a sum
     *                                     of weights is no longer finite.
     * @throws PositionClusteringException if the position needs a new cell and there are already as many as allowed.
     *                                     Then nothing is added.
     */
    public void add(final ECEFPosition position, final double weight) throws PositionClusteringException {
        checkPosition(position);
        final var key = cellOf(position);
        final var existing = cells.get(key);
        final var accumulator = existing != null ? existing : new PositionAccumulator();
        accumulator.add(position, weight);
        if (existing == null) {
            store(key, accumulator);
        }
    }

    /**
     * Gets the number of occupied cells. It is exact.
     *
     * @return the number of cells.
     */
    public int getCellCount() {
        return cells.size();
    }

    /**
     * Removes all accumulated positions. Settings are kept.
     */
    public void reset() {
        cells.clear();
    }

    /**
     * Groups the positions accumulated so far. It does not modify them, so more positions can be added afterwards and
     * this method can be called again. Averages and covariances are approximate, with the accuracy described in
     * this class, even if the exact refinement is enabled, since the positions cannot be read again.
     *
     * @return the clusters, the noise and the global summary.
     * @throws IllegalArgumentException if a sum of weights is not finite.
     */
    public PositionClustering cluster() {
        return approximate(group());
    }

    /**
     * {@inheritDoc}
     *
     * <p>
     * Accumulated positions are removed first, and those of the iterable remain accumulated afterwards. It is read
     * once, or more times with the exact refinement, as described in this class. Averages and covariances are
     * approximate without the exact refinement, and exact with it, with the accuracy described in this class.
     *
     * @throws IllegalArgumentException    {@inheritDoc}
     * @throws PositionClusteringException if more cells than allowed are needed, or the iterable does not return the
     *                                     same number of positions on every reading.
     */
    @Override
    public PositionClustering cluster(final Iterable<NEDPosition> positions) throws PositionClusteringException {
        ClusteringUtils.checkPositions(positions);
        return clusterSource(ClusteringUtils.unitWeighted(positions));
    }

    /**
     * {@inheritDoc}
     *
     * <p>
     * Accumulated positions are removed first, and those of the iterable remain accumulated afterwards. It is read
     * once, or more times with the exact refinement, as described in this class. Averages and covariances are
     * approximate without the exact refinement, and exact with it, with the accuracy described in this class.
     *
     * @throws IllegalArgumentException    {@inheritDoc}
     * @throws PositionClusteringException if more cells than allowed are needed, or the iterable does not return the
     *                                     same number of positions on every reading.
     */
    @Override
    public PositionClustering clusterWeighted(final Iterable<WeightedPosition> positions)
            throws PositionClusteringException {
        ClusteringUtils.checkPositions(positions);
        return clusterSource(positions);
    }

    /**
     * Checks that a position is provided.
     *
     * @param position position to be checked.
     * @throws IllegalArgumentException if it is null.
     */
    private static void checkPosition(final Object position) {
        if (position == null) {
            throw new IllegalArgumentException("position cannot be null");
        }
    }

    /**
     * Finds the representative of the set of an element of a union-find structure, halving paths on the way.
     *
     * @param parents parent of each element.
     * @param element element.
     * @return the representative of its set.
     */
    private static int find(final int[] parents, final int element) {
        var current = element;
        while (parents[current] != current) {
            parents[current] = parents[parents[current]];
            current = parents[current];
        }
        return current;
    }

    /**
     * Gets the cell of a position.
     *
     * @param position position expressed as latitude, longitude and height.
     * @return the key of the cell.
     */
    private CellKey cellOf(final NEDPosition position) {
        final var ecefPosition = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecefPosition);
        return cellOf(ecefPosition);
    }

    /**
     * Gets the cell of a position.
     *
     * @param position ECEF position.
     * @return the key of the cell.
     */
    private CellKey cellOf(final ECEFPosition position) {
        return new CellKey((long) Math.floor(position.getX() / cellSize),
                (long) Math.floor(position.getY() / cellSize), (long) Math.floor(position.getZ() / cellSize));
    }

    /**
     * Stores the accumulator of a new cell, unless it is empty.
     *
     * @param key         key of the cell.
     * @param accumulator accumulator of the cell.
     * @throws PositionClusteringException if there are already as many cells as allowed.
     */
    private void store(final CellKey key, final PositionAccumulator accumulator) throws PositionClusteringException {
        if (accumulator.isEmpty()) {
            return;
        }
        if (cells.size() >= maxCells) {
            throw new PositionClusteringException("more than " + maxCells
                    + " cells are needed: increase the cell size or the maximum number of cells");
        }
        cells.put(key, accumulator);
    }

    /**
     * Clusters the positions of a source.
     *
     * @param source source of weighted positions.
     * @return the result.
     * @throws PositionClusteringException if more cells than allowed are needed, or the source changes between
     *                                     readings.
     */
    private PositionClustering clusterSource(final Iterable<WeightedPosition> source)
            throws PositionClusteringException {
        reset();
        for (final var sample : source) {
            checkPosition(sample);
            add(sample.position(), sample.weight());
        }

        final var grouping = group();
        return exactRefinement ? refine(grouping, source) : approximate(grouping);
    }

    /**
     * Finds the dense cells, joins those that touch and merges their accumulators. Cells are visited in the order of
     * their keys, so that the result does not depend on the order of the positions.
     *
     * @return the groups of cells.
     */
    private Grouping group() {
        final var keys = cells.keySet().toArray(new CellKey[0]);
        Arrays.sort(keys);

        final var indices = HashMap.<CellKey, Integer>newHashMap(keys.length);
        for (var i = 0; i < keys.length; i++) {
            if (isDense(keys[i])) {
                indices.put(keys[i], i);
            }
        }

        final var parents = new int[keys.length];
        Arrays.setAll(parents, i -> i);
        for (var i = 0; i < keys.length; i++) {
            if (indices.containsKey(keys[i])) {
                join(keys[i], i, indices, parents);
            }
        }

        final var clusters = new HashMap<Integer, Group>();
        final var roots = new ArrayList<Integer>();
        final var global = new Group(unbiasedCovariance);
        final var noise = new Group(unbiasedCovariance);
        for (var i = 0; i < keys.length; i++) {
            final var accumulator = cells.get(keys[i]);
            global.add(keys[i], accumulator);
            if (indices.containsKey(keys[i])) {
                final var root = find(parents, i);
                var cluster = clusters.get(root);
                if (cluster == null) {
                    cluster = new Group(unbiasedCovariance);
                    clusters.put(root, cluster);
                    roots.add(root);
                }
                cluster.add(keys[i], accumulator);
            } else {
                noise.add(keys[i], accumulator);
            }
        }

        return new Grouping(roots.stream().map(clusters::get).toList(), global, noise.accumulator.getCount(),
                noise.accumulator.getSumOfWeights());
    }

    /**
     * Indicates whether the sum of weights of a cell and its neighbours reaches the minimum count.
     *
     * @param key key of the cell.
     * @return true if dense.
     */
    private boolean isDense(final CellKey key) {
        var sum = 0.0;
        for (var x = -1; x <= 1; x++) {
            for (var y = -1; y <= 1; y++) {
                for (var z = -1; z <= 1; z++) {
                    final var neighbour = cells.get(key.offset(x, y, z));
                    if (neighbour != null) {
                        sum += neighbour.getSumOfWeights();
                    }
                }
            }
        }
        return sum >= minCount;
    }

    /**
     * Joins a dense cell with its dense neighbours.
     *
     * @param key     key of the cell.
     * @param index   index of the cell.
     * @param indices indices of the dense cells.
     * @param parents union-find structure.
     */
    private void join(final CellKey key, final int index, final Map<CellKey, Integer> indices, final int[] parents) {
        for (var x = -1; x <= 1; x++) {
            for (var y = -1; y <= 1; y++) {
                for (var z = -1; z <= 1; z++) {
                    final var neighbour = indices.get(key.offset(x, y, z));
                    if (neighbour != null) {
                        parents[find(parents, neighbour)] = find(parents, index);
                    }
                }
            }
        }
    }

    /**
     * Builds the result with the approximate summaries of the accumulators.
     *
     * @param grouping groups of cells.
     * @return the result.
     */
    private PositionClustering approximate(final Grouping grouping) {
        final var clusters = grouping.clusters().stream()
                .map(group -> PositionCluster.fromAccumulator(group.accumulator, group.minBound(cellSize),
                        group.maxBound(cellSize)))
                .toList();
        final var global = grouping.global();
        return new PositionClustering(clusters, grouping.noiseCount(), grouping.noiseSumOfWeights(),
                global.accumulator.isEmpty() ? null : PositionCluster.fromAccumulator(global.accumulator,
                        global.minBound(cellSize), global.maxBound(cellSize)));
    }

    /**
     * Builds the result with the exact summaries, reading the source again for each group.
     *
     * @param grouping groups of cells.
     * @param source   source of the positions.
     * @return the result.
     * @throws PositionClusteringException if the source changes between readings.
     */
    private PositionClustering refine(final Grouping grouping, final Iterable<WeightedPosition> source)
            throws PositionClusteringException {
        final var clusters = new ArrayList<PositionCluster>(grouping.clusters().size());
        for (final var group : grouping.clusters()) {
            clusters.add(refine(group, source, sample -> group.cells.contains(cellOf(sample.position()))));
        }
        final var global = grouping.global();
        return new PositionClustering(clusters, grouping.noiseCount(), grouping.noiseSumOfWeights(),
                global.accumulator.isEmpty() ? null : refine(global, source, sample -> true));
    }

    /**
     * Computes the exact summary of a group of cells.
     *
     * @param group  group of cells.
     * @param source source of the positions.
     * @param filter selects the positions of the group.
     * @return the summary, whose average is undefined if the averager cannot compute it.
     * @throws PositionClusteringException if the source changes between readings.
     */
    private PositionCluster refine(final Group group, final Iterable<WeightedPosition> source,
                                   final Predicate<WeightedPosition> filter) throws PositionClusteringException {
        final var view = new FilteredSource(source, filter, group.accumulator.getCount());
        final var averager = PositionAverager.builder()
                .weightedPositionSource(view)
                .method(refinementMethod)
                .unbiasedCovariance(unbiasedCovariance)
                .build();
        PositionAveragingException failure = null;
        try {
            averager.estimate();
        } catch (final PositionAveragingException e) {
            // an undefined average is a valid result of a clustering, not a failure
            failure = e;
        } catch (final NotReadyException e) {
            throw new PositionClusteringException(e);
        }
        if (view.changed) {
            throw new PositionClusteringException("positions changed between readings", failure);
        }
        return PositionCluster.fromAverager(averager, group.accumulator, group.minBound(cellSize),
                group.maxBound(cellSize));
    }

    /**
     * Builder of grid clusterers. Values which are not provided keep their default ones, and they are validated by the
     * setters of the clusterer when it is built.
     */
    public static final class Builder {

        /**
         * Sets the cell size, or null if not provided.
         */
        private Consumer<GridPositionClusterer> cellSize;

        /**
         * Sets the minimum count, or null if not provided.
         */
        private Consumer<GridPositionClusterer> minCount;

        /**
         * Sets the maximum number of cells, or null if not provided.
         */
        private Consumer<GridPositionClusterer> maxCells;

        /**
         * Sets the covariance normalization, or null if not provided.
         */
        private Consumer<GridPositionClusterer> unbiasedCovariance;

        /**
         * Enables or disables the exact refinement, or null if not provided.
         */
        private Consumer<GridPositionClusterer> exactRefinement;

        /**
         * Sets the method of the exact refinement, or null if not provided.
         */
        private Consumer<GridPositionClusterer> refinementMethod;

        /**
         * Constructor.
         */
        private Builder() {
        }

        /**
         * Sets the side of the cells.
         *
         * @param cellSize cell size, in meters.
         * @return this builder.
         * @see GridPositionClusterer#setCellSize(double)
         */
        public Builder cellSize(final double cellSize) {
            this.cellSize = clusterer -> clusterer.setCellSize(cellSize);
            return this;
        }

        /**
         * Sets the minimum count of dense cells.
         *
         * @param minCount minimum count.
         * @return this builder.
         * @see GridPositionClusterer#setMinCount(double)
         */
        public Builder minCount(final double minCount) {
            this.minCount = clusterer -> clusterer.setMinCount(minCount);
            return this;
        }

        /**
         * Sets the maximum number of occupied cells.
         *
         * @param maxCells maximum number of cells.
         * @return this builder.
         * @see GridPositionClusterer#setMaxCells(int)
         */
        public Builder maxCells(final int maxCells) {
            this.maxCells = clusterer -> clusterer.setMaxCells(maxCells);
            return this;
        }

        /**
         * Sets the normalization of covariances.
         *
         * @param unbiasedCovariance true for the unbiased normalization, false for the population one.
         * @return this builder.
         * @see GridPositionClusterer#setUnbiasedCovariance(boolean)
         */
        public Builder unbiasedCovariance(final boolean unbiasedCovariance) {
            this.unbiasedCovariance = clusterer -> clusterer.setUnbiasedCovariance(unbiasedCovariance);
            return this;
        }

        /**
         * Enables or disables the exact refinement.
         *
         * @param exactRefinement true to enable it.
         * @return this builder.
         * @see GridPositionClusterer#setExactRefinement(boolean)
         */
        public Builder exactRefinement(final boolean exactRefinement) {
            this.exactRefinement = clusterer -> clusterer.setExactRefinement(exactRefinement);
            return this;
        }

        /**
         * Sets the method of the exact refinement.
         *
         * @param refinementMethod averaging method.
         * @return this builder.
         * @see GridPositionClusterer#setRefinementMethod(PositionAveragingMethod)
         */
        public Builder refinementMethod(final PositionAveragingMethod refinementMethod) {
            this.refinementMethod = clusterer -> clusterer.setRefinementMethod(refinementMethod);
            return this;
        }

        /**
         * Creates a new grid clusterer and sets the provided values into it. This method can be called more than once,
         * and each call returns a new instance.
         *
         * @return a new clusterer.
         * @throws IllegalArgumentException if any of the provided values is invalid.
         */
        public GridPositionClusterer build() {
            final var clusterer = new GridPositionClusterer();
            Stream.of(cellSize, minCount, maxCells, unbiasedCovariance, exactRefinement, refinementMethod)
                    .filter(Objects::nonNull)
                    .forEach(setting -> setting.accept(clusterer));
            return clusterer;
        }
    }

    /**
     * Cells merged together.
     */
    private static final class Group {

        /**
         * Accumulation of the positions of the cells.
         */
        private final PositionAccumulator accumulator = new PositionAccumulator();

        /**
         * Keys of the cells.
         */
        private final Set<CellKey> cells = new HashSet<>();

        /**
         * Smallest indices of the cells.
         */
        private CellKey min;

        /**
         * Largest indices of the cells.
         */
        private CellKey max;

        /**
         * Constructor.
         *
         * @param unbiasedCovariance true for the unbiased normalization of covariances.
         */
        private Group(final boolean unbiasedCovariance) {
            accumulator.setUnbiasedCovariance(unbiasedCovariance);
        }

        /**
         * Adds a cell.
         *
         * @param key  key of the cell.
         * @param cell accumulator of the cell.
         */
        private void add(final CellKey key, final PositionAccumulator cell) {
            accumulator.merge(cell);
            cells.add(key);
            min = min == null ? key
                    : new CellKey(Math.min(min.x(), key.x()), Math.min(min.y(), key.y()), Math.min(min.z(), key.z()));
            max = max == null ? key
                    : new CellKey(Math.max(max.x(), key.x()), Math.max(max.y(), key.y()), Math.max(max.z(), key.z()));
        }

        /**
         * Gets the smallest coordinates of the box of the cells.
         *
         * @param cellSize side of the cells.
         * @return a new position.
         */
        private ECEFPosition minBound(final double cellSize) {
            return new ECEFPosition(min.x() * cellSize, min.y() * cellSize, min.z() * cellSize);
        }

        /**
         * Gets the largest coordinates of the box of the cells.
         *
         * @param cellSize side of the cells.
         * @return a new position.
         */
        private ECEFPosition maxBound(final double cellSize) {
            return new ECEFPosition((max.x() + 1) * cellSize, (max.y() + 1) * cellSize, (max.z() + 1) * cellSize);
        }
    }

    /**
     * Positions of a source selected by a filter, which checks that every complete reading returns as many positions of
     * non-zero weight as expected.
     */
    private static final class FilteredSource implements Iterable<WeightedPosition> {

        /**
         * Source of all positions.
         */
        private final Iterable<WeightedPosition> source;

        /**
         * Selects the positions.
         */
        private final Predicate<WeightedPosition> filter;

        /**
         * Expected number of selected positions of non-zero weight.
         */
        private final long expectedCount;

        /**
         * Indicates whether a reading returned a different number of positions.
         */
        private boolean changed;

        /**
         * Constructor.
         *
         * @param source        source of all positions.
         * @param filter        selects the positions.
         * @param expectedCount expected number of selected positions of non-zero weight.
         */
        private FilteredSource(final Iterable<WeightedPosition> source, final Predicate<WeightedPosition> filter,
                               final long expectedCount) {
            this.source = source;
            this.filter = filter;
            this.expectedCount = expectedCount;
        }

        @Override
        public Iterator<WeightedPosition> iterator() {
            final var iterator = source.iterator();
            return new Iterator<>() {
                private WeightedPosition next;

                private boolean hasElement;

                private long count;

                @Override
                public boolean hasNext() {
                    while (!hasElement && iterator.hasNext()) {
                        final var sample = iterator.next();
                        // invalid elements are passed on, so that the averager rejects them
                        if (sample == null || sample.position() == null || filter.test(sample)) {
                            next = sample;
                            hasElement = true;
                        }
                    }
                    if (!hasElement && count != expectedCount) {
                        changed = true;
                    }
                    return hasElement;
                }

                @Override
                public WeightedPosition next() {
                    if (!hasNext()) {
                        throw new NoSuchElementException();
                    }
                    hasElement = false;
                    if (next != null && next.weight() > 0.0) {
                        count++;
                    }
                    return next;
                }
            };
        }
    }

    /**
     * Key of a cell: its indices along the ECEF axes.
     *
     * @param x index along the x axis.
     * @param y index along the y axis.
     * @param z index along the z axis.
     */
    private record CellKey(long x, long y, long z) implements Comparable<CellKey> {

        @Override
        public int compareTo(final CellKey other) {
            var result = Long.compare(x, other.x);
            if (result == 0) {
                result = Long.compare(y, other.y);
            }
            return result != 0 ? result : Long.compare(z, other.z);
        }

        /**
         * Gets the key of another cell relative to this one.
         *
         * @param dx offset along the x axis.
         * @param dy offset along the y axis.
         * @param dz offset along the z axis.
         * @return a new key.
         */
        private CellKey offset(final int dx, final int dy, final int dz) {
            return new CellKey(x + dx, y + dy, z + dz);
        }
    }

    /**
     * Cells grouped into clusters.
     *
     * @param clusters          cells of each cluster.
     * @param global            every cell.
     * @param noiseCount        number of positions in cells belonging to no cluster.
     * @param noiseSumOfWeights sum of the weights of those positions.
     */
    private record Grouping(List<Group> clusters, Group global, long noiseCount, double noiseSumOfWeights) {
    }
}
