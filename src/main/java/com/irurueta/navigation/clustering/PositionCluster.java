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

import com.irurueta.algebra.Matrix;
import com.irurueta.navigation.averaging.PositionAccumulator;
import com.irurueta.navigation.averaging.PositionAverager;
import com.irurueta.navigation.averaging.PositionAveragingException;
import com.irurueta.navigation.averaging.PositionWithCovariance;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.geodesic.Geodesic;

/**
 * Summary of a set of positions: those of one cluster, or all the positions of a clustering.
 *
 * <p>
 * The number of positions and the sum of their weights are those of the positions of non-zero weight of the set. The
 * average position and its covariances are either <b>exact</b> ({@link #isExact()}), when they were computed by a
 * {@link PositionAverager} from the positions themselves, with the method it was given, or <b>approximate</b>, when
 * they are the one-pass surface results of a {@link PositionAccumulator}, whose accuracy is described there.
 *
 * <p>
 * Here exact means computed from the positions with the averaging method: within rounding error for the {@code ECEF}
 * and {@code N_VECTOR} methods, and iteratively, to the tolerance of the averager, for the {@code GEODESIC} one. Close
 * to the polar axis, but not on it (within about 1 m of it), a position obtained by converting an ECEF centroid, as the
 * approximate average and that of the {@code ECEF} method are, can have a horizontal error of about 15 cm near the
 * surface of the Earth, and more at larger heights (see
 * {@link com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter}). The ECEF average of an exact summary
 * of the {@code ECEF} method is not converted and is not affected.
 *
 * <p>
 * The average of some sets is undefined, for example of positions spread around the whole Earth. Then
 * {@link #isAverageDefined()} is false and the getters of positions and covariances return null, while the number of
 * positions, the sum of weights, the mean resultant length and the bounds are still available.
 *
 * <p>
 * Covariances are 3x3 matrices expressed in square meters in the NED (north, east, down) axes at
 * {@link #getAveragePosition()}.
 *
 * <p>
 * Instances are immutable: everything is copied when it is given and when it is returned.
 */
public final class PositionCluster {

    /**
     * Number of positions of non-zero weight.
     */
    private final long count;

    /**
     * Sum of the weights of the positions.
     */
    private final double sumOfWeights;

    /**
     * Mean resultant length of the n-vectors of the positions.
     */
    private final double meanResultantLength;

    /**
     * Smallest ECEF coordinates of the bounding box, in meters.
     */
    private final ECEFPosition minEcefBound;

    /**
     * Largest ECEF coordinates of the bounding box, in meters.
     */
    private final ECEFPosition maxEcefBound;

    /**
     * Indicates whether the summary was computed from the positions themselves.
     */
    private final boolean exact;

    /**
     * Average position and covariances, or null if the average is undefined.
     */
    private final Average average;

    /**
     * Constructor.
     *
     * @param accumulator         accumulator providing the number of positions and the sum of weights.
     * @param meanResultantLength mean resultant length of the positions.
     * @param minEcefBound        smallest ECEF coordinates of the bounding box, which is copied.
     * @param maxEcefBound        largest ECEF coordinates of the bounding box, which is copied.
     * @param exact               true if the summary was computed from the positions themselves.
     * @param average             average, or null if undefined.
     */
    private PositionCluster(final PositionAccumulator accumulator, final double meanResultantLength,
                            final ECEFPosition minEcefBound, final ECEFPosition maxEcefBound, final boolean exact,
                            final Average average) {
        count = accumulator.getCount();
        sumOfWeights = accumulator.getSumOfWeights();
        this.meanResultantLength = meanResultantLength;
        this.minEcefBound = new ECEFPosition(minEcefBound);
        this.maxEcefBound = new ECEFPosition(maxEcefBound);
        this.exact = exact;
        this.average = average;
    }

    /**
     * Gets the number of positions of non-zero weight. It is exact.
     *
     * @return the number of positions.
     */
    public long getCount() {
        return count;
    }

    /**
     * Gets the sum of the weights of the positions, which is their number when no weights are given. It
     * is exact, within rounding error.
     *
     * @return the sum of weights.
     */
    public double getSumOfWeights() {
        return sumOfWeights;
    }

    /**
     * Gets the average position, with latitude and longitude expressed in radians and height in meters. It is exact or
     * approximate as indicated by {@link #isExact()}, with the accuracy described in this class.
     *
     * @return a new position, or null if the average is undefined.
     */
    public NEDPosition getAveragePosition() {
        return average != null ? new NEDPosition(average.position()) : null;
    }

    /**
     * Gets the average position expressed in ECEF coordinates, in meters. It is exact or approximate as indicated by
     * {@link #isExact()}, with the accuracy described in this class.
     *
     * @return a new position, or null if the average is undefined.
     */
    public ECEFPosition getAverageEcefPosition() {
        return average != null ? new ECEFPosition(average.ecefPosition()) : null;
    }

    /**
     * Gets the covariance of the positions, in the NED axes at the average position. It is exact or approximate as
     * indicated by {@link #isExact()}, with the accuracy described in this class.
     *
     * @return a new 3x3 matrix, or null if the average is undefined.
     */
    public Matrix getCovariance() {
        return average != null ? new Matrix(average.covariance()) : null;
    }

    /**
     * Gets the covariance of the average position, which is only valid for independent positions. It is exact or
     * approximate as indicated by {@link #isExact()}, with the accuracy described in this class.
     *
     * @return a new 3x3 matrix, or null if the average is undefined.
     */
    public Matrix getAverageCovariance() {
        return average != null ? new Matrix(average.averageCovariance()) : null;
    }

    /**
     * Gets the average position together with the covariance of the positions, as given by
     * {@link #getAveragePosition()} and {@link #getCovariance()}, exact or approximate as those are.
     *
     * @return a new value, or null if the average is undefined.
     * @throws IllegalArgumentException if the position or its covariance is not accepted by
     *                                  {@link PositionWithCovariance}, which only happens with unrealistic heights.
     */
    public PositionWithCovariance getPositionWithCovariance() {
        return average != null
                ? new PositionWithCovariance(average.position(), average.covariance(), average.geodesic()) : null;
    }

    /**
     * Gets the average position together with its own covariance, as given by {@link #getAveragePosition()} and
     * {@link #getAverageCovariance()}, exact or approximate as those are.
     *
     * @return a new value, or null if the average is undefined.
     * @throws IllegalArgumentException if the position or its covariance is not accepted by
     *                                  {@link PositionWithCovariance}, which only happens with unrealistic heights.
     */
    public PositionWithCovariance getPositionWithAverageCovariance() {
        return average != null
                ? new PositionWithCovariance(average.position(), average.averageCovariance(), average.geodesic())
                : null;
    }

    /**
     * Gets the mean resultant length of the n-vectors of the positions, within [0, 1]. It is close to 1 for clustered
     * positions and close to 0 when the mean is ill-defined. It is exact, within rounding error.
     *
     * @return the mean resultant length.
     */
    public double getMeanResultantLength() {
        return meanResultantLength;
    }

    /**
     * Gets the smallest ECEF coordinates, in meters, of the box bounding the cluster. Depending on the clusterer, it is
     * the box of the cells of the cluster or the box of its positions. It is
     * exact, within rounding error, for that definition.
     *
     * @return a new position.
     */
    public ECEFPosition getMinEcefBound() {
        return new ECEFPosition(minEcefBound);
    }

    /**
     * Gets the largest ECEF coordinates, in meters, of the box bounding the cluster. Depending on the clusterer, it is
     * the box of the cells of the cluster or the box of its positions. It is
     * exact, within rounding error, for that definition.
     *
     * @return a new position.
     */
    public ECEFPosition getMaxEcefBound() {
        return new ECEFPosition(maxEcefBound);
    }

    /**
     * Indicates whether the average position and its covariances were computed by a {@link PositionAverager} from the
     * positions themselves. Otherwise they are the approximate one-pass results of a {@link PositionAccumulator}.
     *
     * @return true if exact, in the sense described in this class, false if approximate.
     */
    public boolean isExact() {
        return exact;
    }

    /**
     * Indicates whether the average position, and therefore its covariances, is defined.
     *
     * @return true if defined.
     */
    public boolean isAverageDefined() {
        return average != null;
    }

    /**
     * Creates the approximate summary of the positions of an accumulator, using its surface results and its settings.
     *
     * @param accumulator  non-empty accumulator of the positions, to which no reference is kept.
     * @param minEcefBound smallest ECEF coordinates of the bounding box.
     * @param maxEcefBound largest ECEF coordinates of the bounding box.
     * @return a new summary, whose average is undefined if that of the accumulator is.
     */
    static PositionCluster fromAccumulator(final PositionAccumulator accumulator, final ECEFPosition minEcefBound,
                                           final ECEFPosition maxEcefBound) {
        return new PositionCluster(accumulator, accumulator.getMeanResultantLength(), minEcefBound, maxEcefBound,
                false, averageOf(accumulator));
    }

    /**
     * Creates the exact summary of the positions of an averager.
     *
     * @param averager     averager after estimating. If its estimation failed, the average of the summary is
     *                     undefined. No reference to it is kept.
     * @param accumulator  non-empty accumulator of the same positions, which provides what the averager does not: their
     *                     number and sum of weights, and their mean resultant length if the estimation failed.
     * @param minEcefBound smallest ECEF coordinates of the bounding box.
     * @param maxEcefBound largest ECEF coordinates of the bounding box.
     * @return a new summary.
     */
    static PositionCluster fromAverager(final PositionAverager averager, final PositionAccumulator accumulator,
                                        final ECEFPosition minEcefBound, final ECEFPosition maxEcefBound) {
        final var position = averager.getAveragePosition();
        if (position == null) {
            return new PositionCluster(accumulator, accumulator.getMeanResultantLength(), minEcefBound, maxEcefBound,
                    true, null);
        }
        final var average = new Average(position, averager.getAverageEcefPosition(), averager.getCovariance(),
                averager.getAverageCovariance(), averager.getGeodesic());
        return new PositionCluster(accumulator, averager.getMeanResultantLength(), minEcefBound, maxEcefBound, true,
                average);
    }

    /**
     * Gets the surface results of an accumulator.
     *
     * @param accumulator accumulator of the positions.
     * @return the average, or null if it is undefined.
     */
    private static Average averageOf(final PositionAccumulator accumulator) {
        try {
            return new Average(accumulator.getAveragePosition(), accumulator.getAverageEcefPosition(),
                    accumulator.getCovariance(), accumulator.getAverageCovariance(), Geodesic.WGS84);
        } catch (final PositionAveragingException e) {
            // an undefined average is a valid result of a clustering, not a failure
            return null;
        }
    }

    /**
     * Average position and its covariances.
     *
     * @param position          average position.
     * @param ecefPosition      average position in ECEF coordinates.
     * @param covariance        covariance of the positions.
     * @param averageCovariance covariance of the average position.
     * @param geodesic          ellipsoid used to compute them.
     */
    private record Average(NEDPosition position, ECEFPosition ecefPosition, Matrix covariance,
                           Matrix averageCovariance, Geodesic geodesic) {
    }
}
