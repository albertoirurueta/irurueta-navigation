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
 * Computes the average of several positions on the Earth, expressed as latitude, longitude and height, together with
 * the covariance of those positions.
 *
 * <p>
 * Averaging latitude and longitude as plain numbers fails at the &plusmn;180&deg; meridian and around the poles, and a
 * plain Euclidean centroid in ECEF coordinates sinks below the surface as the positions spread. Averages are computed
 * with a {@link com.irurueta.navigation.averaging.PositionAverager}. The available strategies are listed in
 * {@link com.irurueta.navigation.averaging.PositionAveragingMethod}, and failures to obtain a mean are reported with a
 * {@link com.irurueta.navigation.averaging.PositionAveragingException}.
 *
 * <p>
 * Large or partitioned data can be averaged one position at a time, in constant memory, with a
 * {@link com.irurueta.navigation.averaging.PositionAccumulator}, whose surface results are approximate, and inputs with
 * weights are given as {@link com.irurueta.navigation.averaging.WeightedPosition} elements.
 *
 * <p>
 * A position and the covariance of its error, or of a cloud of positions around it, are held together by a
 * {@link com.irurueta.navigation.averaging.PositionWithCovariance}, which provides their confidence regions and tests
 * whether other positions are inside them.
 */
package com.irurueta.navigation.averaging;
