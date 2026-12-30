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

import com.irurueta.navigation.averaging.WeightedPosition;
import com.irurueta.navigation.frames.NEDPosition;

/**
 * Groups positions into clusters.
 *
 * <p>
 * Positions have latitude and longitude expressed in radians and height in meters. They must have finite coordinates
 * and a latitude within [-PI/2, PI/2], and weights must be finite and not negative. A position of zero weight is
 * ignored: it is not counted anywhere.
 *
 * <p>
 * The given iterable may be read more than once, depending on the implementation and its settings, so it must return
 * the same elements every time. Implementations read the values of each element at once and keep no reference to it,
 * so a source may reuse one {@link NEDPosition} or {@link WeightedPosition} instance.
 *
 * <p>
 * Whether the average positions and covariances of the result are exact or approximate depends on the implementation
 * and its settings, as reported by {@link PositionCluster#isExact()} and described in {@link PositionCluster}.
 */
public interface PositionClusterer {

    /**
     * Groups positions, all with unit weight, into clusters.
     *
     * @param positions positions to be grouped. It can be empty, which gives a result without clusters.
     * @return the clusters, the noise and the global summary.
     * @throws IllegalArgumentException    if the iterable or any of its elements is null or invalid.
     * @throws PositionClusteringException if the clustering cannot be completed.
     */
    PositionClustering cluster(Iterable<NEDPosition> positions) throws PositionClusteringException;

    /**
     * Groups weighted positions into clusters.
     *
     * @param positions positions to be grouped, with their weights. It can be empty, which gives a result without
     *                  clusters.
     * @return the clusters, the noise and the global summary.
     * @throws IllegalArgumentException    if the iterable, any of its elements or any position is null or invalid, or a
     *                                     weight is negative or not finite.
     * @throws PositionClusteringException if the clustering cannot be completed.
     */
    PositionClustering clusterWeighted(Iterable<WeightedPosition> positions) throws PositionClusteringException;
}
