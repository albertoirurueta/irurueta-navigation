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

/**
 * Groups positions on the Earth into clusters of nearby positions, and summarizes each one with its number of
 * positions, sum of weights, average position and covariance.
 *
 * <p>
 * Clusterers implement {@link com.irurueta.navigation.clustering.PositionClusterer} and return a
 * {@link com.irurueta.navigation.clustering.PositionClustering}, which holds one
 * {@link com.irurueta.navigation.clustering.PositionCluster} per cluster, the number of positions that belong to none
 * of them (noise) and a summary of all positions. Failures are reported with a
 * {@link com.irurueta.navigation.clustering.PositionClusteringException}.
 *
 * <p>
 * The available clusterers are:
 * <ul>
 *     <li>{@link com.irurueta.navigation.clustering.GridPositionClusterer}, which reads positions in one pass without
 *     storing them, using a grid of cubic cells in ECEF coordinates.</li>
 *     <li>{@link com.irurueta.navigation.clustering.DbscanPositionClusterer}, which keeps all positions in memory and
 *     measures the density around each one with DBSCAN.</li>
 * </ul>
 */
package com.irurueta.navigation.clustering;
