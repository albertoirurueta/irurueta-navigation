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
package com.irurueta.navigation.averaging;

import com.irurueta.algebra.Matrix;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionCovarianceConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.geodesic.Geodesic;

/**
 * Averages positions one by one, in constant memory, and merges partial results.
 *
 * <p>
 * No position is stored: the state is a fixed set of numbers (running weighted moments of the ECEF coordinates and of
 * the height, and the running mean of the unit normals to the ellipsoid, or n-vectors), which takes about 200 bytes
 * whatever the number of positions. Results can be read at any time, and more positions can be added afterwards. Two
 * accumulators, for example of two parts of the data processed in parallel, are combined with
 * {@link #merge(PositionAccumulator)}, which gives the result of a single accumulation within rounding error.
 *
 * <p>
 * <b>Exact results</b>, where exact means equal within rounding error to those of {@link PositionAverager}, which
 * shares the limit near the polar axis described below:
 * <ul>
 *     <li>
 *         {@link #getCentroid()}, {@link #getCentroidPosition()}, {@link #getEcefCovariance()} and
 *         {@link #getCentroidCovariance()}, which are the mean and covariance of the
 *         {@link PositionAveragingMethod#ECEF} method.
 *     </li>
 *     <li>
 *         {@link #getNVectorAveragePosition()}, which is the mean of the {@link PositionAveragingMethod#N_VECTOR}
 *         method. The covariance of that method needs the residuals from the final mean, so it is not available here.
 *     </li>
 * </ul>
 *
 * <p>
 * <b>Approximate results:</b> the surface mean, {@link #getAveragePosition()}, has the latitude and longitude of the
 * ECEF centroid and the mean height. Its covariance, {@link #getCovariance()}, takes the north and east block from the
 * ECEF covariance rotated into the NED axes at that position, the down variance from the variance of the height, and
 * the north-down and east-down terms from the covariance between the ECEF coordinates and the height. The latter is
 * accumulated on its own, because rotating the ECEF covariance alone lets the curvature of the Earth leak into the down
 * axis. The height variance is exact, within rounding error. The difference with the
 * {@link PositionAveragingMethod#GEODESIC} method, measured for 200000 normally distributed positions around 41.4&deg;N
 * 2.2&deg;E at 100 m of height, with a north standard deviation three times the east one, is:
 *
 * <table>
 *     <caption>Accuracy of the one-pass surface results with respect to the geodesic method</caption>
 *     <tr><th>East standard deviation</th><th>Mean</th><th>Horizontal covariance, relative</th></tr>
 *     <tr><td>10 m</td><td>0.8 &micro;m</td><td>3.1e-5</td></tr>
 *     <tr><td>1 km</td><td>3.7 &micro;m</td><td>3.1e-5</td></tr>
 *     <tr><td>10 km</td><td>0.5 mm</td><td>9e-6</td></tr>
 *     <tr><td>100 km</td><td>0.33 m</td><td>2.3e-3</td></tr>
 * </table>
 *
 * <p>
 * The surface results are meant for spreads up to about 100 km. Beyond that, use {@link PositionAverager}.
 * Horizontal terms of the surface covariance correspond to distances at the height of the positions, while those of the
 * {@code GEODESIC} and {@code N_VECTOR} methods of {@link PositionAverager} correspond to distances on the ellipsoid:
 * at a mean height {@code h} and for a radius of the Earth {@code R}, the former are larger by a factor of about
 * {@code (1 + h / R)^2}. At the 100 m of height of the table that factor exceeds 1 by about 3.1e-5, which is the
 * relative difference of the covariance up to 1 km. At larger spreads other effects add to it, partly cancelling it at
 * 10 km and dominating it at 100 km.
 *
 * <p>
 * <b>Near the polar axis.</b> Latitude, longitude and height are obtained from ECEF coordinates with
 * {@link ECEFtoNEDPositionConverter}, which loses accuracy close to the polar axis, but not on it: within about 1 m of
 * it the horizontal position error can reach about 15 cm near the surface of the Earth, and more at larger heights.
 * {@link #getCentroidPosition()}, {@link #getAveragePosition()} and the results derived from them
 * ({@link #getAverageEcefPosition()}, {@link #getPositionWithCovariance()} and
 * {@link #getPositionWithAverageCovariance()}) are subject to that limit, and so are the results of
 * {@link PositionAverager} obtained in the same way. {@link #getCentroid()}, which stays in ECEF coordinates, is not
 * affected, nor is the computation of the n-vector mean from the n-vectors, although positions added in ECEF
 * coordinates are converted with that converter before being accumulated.
 *
 * <p>
 * All conversions and results use the WGS84 ellipsoid. Positions with zero weight are ignored. Covariances are zero
 * when there is only one position. This class is not thread safe.
 *
 * <p>
 * This is implemented here because the dependencies do not cover it:
 * {@code MeasurementNoiseCovarianceEstimator} is unweighted, only computes the population covariance and cannot merge
 * two partial results.
 *
 * <p>
 * <b>Sources:</b>
 * <ul>
 *     <li>
 *         B. P. Welford, "Note on a Method for Calculating Corrected Sums of Squares and Products",
 *         <i>Technometrics</i>, vol. 4, no. 3, pp. 419-420, 1962 (incremental update).
 *     </li>
 *     <li>
 *         D. H. D. West, "Updating mean and variance estimates: an improved method", <i>Communications of the ACM</i>,
 *         vol. 22, no. 9, pp. 532-535, 1979 (incremental update with weights).
 *     </li>
 *     <li>
 *         T. F. Chan, G. H. Golub and R. J. LeVeque, "Algorithms for Computing the Sample Variance: Analysis and
 *         Recommendations", <i>The American Statistician</i>, vol. 37, no. 3, pp. 242-247, 1983 (combination of
 *         partial results).
 *     </li>
 *     <li>
 *         K. Gade, "A Non-singular Horizontal Position Representation", <i>The Journal of Navigation</i>, vol. 63,
 *         no. 3, pp. 395-417, 2010 (mean of n-vectors).
 *     </li>
 * </ul>
 */
public final class PositionAccumulator {

    /**
     * Mean resultant length of the n-vectors below which the mean is considered undefined.
     */
    static final double MIN_MEAN_RESULTANT_LENGTH = 1e-12;

    /**
     * Number of components of a position.
     */
    private static final int COMPONENTS = 3;

    /**
     * Message of the exception thrown when a position is missing.
     */
    private static final String NULL_POSITION = "position cannot be null";

    /**
     * Number of positions of non-zero weight.
     */
    private long count;

    /**
     * Sum of weights.
     */
    private double sumOfWeights;

    /**
     * Sum of squared weights divided by the squared sum of weights. Keeping this ratio, instead of the sum of squared
     * weights, cannot overflow.
     */
    private double squaredWeightsRatio;

    /**
     * One minus {@link #squaredWeightsRatio}, accumulated on its own to avoid cancellation errors.
     */
    private double unbiasedRatio;

    /**
     * Mean of the ECEF x coordinates, in meters.
     */
    private double meanX;

    /**
     * Mean of the ECEF y coordinates, in meters.
     */
    private double meanY;

    /**
     * Mean of the ECEF z coordinates, in meters.
     */
    private double meanZ;

    /**
     * Population variance of the ECEF x coordinates, in square meters.
     */
    private double varianceX;

    /**
     * Population covariance of the ECEF x and y coordinates, in square meters.
     */
    private double covarianceXY;

    /**
     * Population covariance of the ECEF x and z coordinates, in square meters.
     */
    private double covarianceXZ;

    /**
     * Population variance of the ECEF y coordinates, in square meters.
     */
    private double varianceY;

    /**
     * Population covariance of the ECEF y and z coordinates, in square meters.
     */
    private double covarianceYZ;

    /**
     * Population variance of the ECEF z coordinates, in square meters.
     */
    private double varianceZ;

    /**
     * Mean height, in meters.
     */
    private double meanHeight;

    /**
     * Population variance of the heights, in square meters.
     */
    private double varianceHeight;

    /**
     * Population covariance of the ECEF x coordinates and the heights, in square meters.
     */
    private double covarianceXHeight;

    /**
     * Population covariance of the ECEF y coordinates and the heights, in square meters.
     */
    private double covarianceYHeight;

    /**
     * Population covariance of the ECEF z coordinates and the heights, in square meters.
     */
    private double covarianceZHeight;

    /**
     * Mean of the x components of the n-vectors.
     */
    private double meanNVectorX;

    /**
     * Mean of the y components of the n-vectors.
     */
    private double meanNVectorY;

    /**
     * Mean of the z components of the n-vectors.
     */
    private double meanNVectorZ;

    /**
     * Indicates whether the unbiased normalization is used in covariances.
     */
    private boolean unbiasedCovariance;

    /**
     * Constructor. Creates an empty accumulator with unbiased covariances.
     */
    public PositionAccumulator() {
        unbiasedCovariance = true;
    }

    /**
     * Constructor. Creates a copy of another accumulator, with the same contents and settings.
     *
     * @param other accumulator to be copied.
     * @throws IllegalArgumentException if the accumulator is null.
     */
    public PositionAccumulator(final PositionAccumulator other) {
        checkNotNull(other);
        unbiasedCovariance = other.unbiasedCovariance;
        merge(other);
    }

    /**
     * Adds a position with unit weight.
     *
     * @param position position, with latitude and longitude expressed in radians and height in meters. No reference to
     *                 it is kept.
     * @throws IllegalArgumentException if the position is null, a coordinate is not finite, the latitude is outside
     *                                  [-PI/2, PI/2] or the sum of weights is no longer finite.
     */
    public void add(final NEDPosition position) {
        add(position, 1.0);
    }

    /**
     * Adds a weighted position. A position of zero weight is ignored and not counted.
     *
     * @param position position, with latitude and longitude expressed in radians and height in meters. No reference to
     *                 it is kept.
     * @param weight   weight of the position.
     * @throws IllegalArgumentException if the position is null, a coordinate is not finite, the latitude is outside
     *                                  [-PI/2, PI/2], the weight is negative or not finite, or the sum of weights is no
     *                                  longer finite.
     */
    public void add(final NEDPosition position, final double weight) {
        if (position == null) {
            throw new IllegalArgumentException(NULL_POSITION);
        }
        if (!isFinite(position)) {
            throw new IllegalArgumentException("position must have finite coordinates");
        }
        if (Math.abs(position.getLatitude()) > Math.PI / 2.0) {
            throw new IllegalArgumentException("latitude of position must be within [-PI/2, PI/2]");
        }
        checkWeight(weight);

        final var ecefPosition = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecefPosition);
        accumulate(ecefPosition, position, weight);
    }

    /**
     * Adds a position expressed in ECEF coordinates, with unit weight.
     *
     * @param position ECEF position, in meters. No reference to it is kept.
     * @throws IllegalArgumentException if the position is null, it is within 43 km of the center of the Earth, its
     *                                  distance to it is not finite or the sum of weights is no longer finite.
     */
    public void add(final ECEFPosition position) {
        add(position, 1.0);
    }

    /**
     * Adds a weighted position expressed in ECEF coordinates. A position of zero weight is ignored and not counted.
     *
     * @param position ECEF position, in meters. No reference to it is kept.
     * @param weight   weight of the position.
     * @throws IllegalArgumentException if the position is null, it is within 43 km of the center of the Earth, its
     *                                  distance to it is not finite, the weight is negative or not finite, or the sum
     *                                  of weights is no longer finite.
     */
    public void add(final ECEFPosition position, final double weight) {
        if (position == null) {
            throw new IllegalArgumentException(NULL_POSITION);
        }
        final var norm = position.getNorm();
        if (!Double.isFinite(norm) || norm < ECEFtoNEDPositionConverter.MIN_DISTANCE_TO_EARTH_CENTER) {
            throw new IllegalArgumentException(
                    "distance of position to the center of the Earth must be finite and at least 43 km");
        }
        checkWeight(weight);

        final var nedPosition = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(position, nedPosition);
        if (!isFinite(nedPosition)) {
            throw new IllegalArgumentException("position cannot be converted to finite coordinates");
        }
        accumulate(position, nedPosition, weight);
    }

    /**
     * Adds the positions of another accumulator, giving the same results, within rounding error, as if they had been
     * added to this one. The settings of this accumulator are kept.
     *
     * @param other accumulator to be added, which is not modified. It can be this instance, which then counts every
     *              position twice.
     * @throws IllegalArgumentException if the accumulator is null, or the sum of weights is no longer finite.
     */
    public void merge(final PositionAccumulator other) {
        checkNotNull(other);
        if (other.count == 0) {
            return;
        }

        // the other instance can be this one: each of its fields is read before the same field is updated
        final var total = finiteSum(sumOfWeights, other.sumOfWeights);
        final var alpha = sumOfWeights / total;
        final var beta = other.sumOfWeights / total;
        final var product = alpha * beta;

        final var dx = other.meanX - meanX;
        final var dy = other.meanY - meanY;
        final var dz = other.meanZ - meanZ;
        final var dh = other.meanHeight - meanHeight;

        varianceX = alpha * varianceX + beta * other.varianceX + product * dx * dx;
        covarianceXY = alpha * covarianceXY + beta * other.covarianceXY + product * dx * dy;
        covarianceXZ = alpha * covarianceXZ + beta * other.covarianceXZ + product * dx * dz;
        varianceY = alpha * varianceY + beta * other.varianceY + product * dy * dy;
        covarianceYZ = alpha * covarianceYZ + beta * other.covarianceYZ + product * dy * dz;
        varianceZ = alpha * varianceZ + beta * other.varianceZ + product * dz * dz;
        varianceHeight = alpha * varianceHeight + beta * other.varianceHeight + product * dh * dh;
        covarianceXHeight = alpha * covarianceXHeight + beta * other.covarianceXHeight + product * dx * dh;
        covarianceYHeight = alpha * covarianceYHeight + beta * other.covarianceYHeight + product * dy * dh;
        covarianceZHeight = alpha * covarianceZHeight + beta * other.covarianceZHeight + product * dz * dh;

        meanX += beta * dx;
        meanY += beta * dy;
        meanZ += beta * dz;
        meanHeight += beta * dh;
        meanNVectorX += beta * (other.meanNVectorX - meanNVectorX);
        meanNVectorY += beta * (other.meanNVectorY - meanNVectorY);
        meanNVectorZ += beta * (other.meanNVectorZ - meanNVectorZ);

        squaredWeightsRatio = alpha * alpha * squaredWeightsRatio + beta * beta * other.squaredWeightsRatio;
        unbiasedRatio = alpha * alpha * unbiasedRatio + beta * beta * other.unbiasedRatio + 2.0 * product;
        sumOfWeights = total;
        count += other.count;
    }

    /**
     * Removes all positions. Settings are kept.
     */
    public void reset() {
        count = 0;
        sumOfWeights = 0.0;
        squaredWeightsRatio = 0.0;
        unbiasedRatio = 0.0;
        meanX = 0.0;
        meanY = 0.0;
        meanZ = 0.0;
        varianceX = 0.0;
        covarianceXY = 0.0;
        covarianceXZ = 0.0;
        varianceY = 0.0;
        covarianceYZ = 0.0;
        varianceZ = 0.0;
        meanHeight = 0.0;
        varianceHeight = 0.0;
        covarianceXHeight = 0.0;
        covarianceYHeight = 0.0;
        covarianceZHeight = 0.0;
        meanNVectorX = 0.0;
        meanNVectorY = 0.0;
        meanNVectorZ = 0.0;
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
     * Sets whether covariances use the unbiased normalization {@code W - sum(w^2) / W}, or the population one
     * {@code W}, where {@code W} is the sum of the weights. It is applied when results are read, so it can be changed
     * at any time.
     *
     * @param unbiasedCovariance true for the unbiased normalization, false for the population one.
     */
    public void setUnbiasedCovariance(final boolean unbiasedCovariance) {
        this.unbiasedCovariance = unbiasedCovariance;
    }

    /**
     * Gets the number of positions of non-zero weight that have been added. This result is exact.
     *
     * @return the number of positions.
     */
    public long getCount() {
        return count;
    }

    /**
     * Gets the sum of the weights of the positions. This result is exact, within rounding error.
     *
     * @return the sum of weights, which is 0 when empty.
     */
    public double getSumOfWeights() {
        return sumOfWeights;
    }

    /**
     * Indicates whether no position of non-zero weight has been added.
     *
     * @return true if empty.
     */
    public boolean isEmpty() {
        return count == 0;
    }

    /**
     * Gets the mean resultant length of the n-vectors of the positions, within [0, 1]. It is close to 1 for clustered
     * positions and close to 0 when the mean is ill-defined. This result is exact, within rounding error.
     *
     * @return the mean resultant length, or NaN if empty.
     */
    public double getMeanResultantLength() {
        if (isEmpty()) {
            return Double.NaN;
        }
        return Math.min(1.0, Math.hypot(Math.hypot(meanNVectorX, meanNVectorY), meanNVectorZ));
    }

    /**
     * Gets the weighted centroid of the positions in ECEF coordinates. This result is exact, within rounding error: it
     * is the mean of the {@link PositionAveragingMethod#ECEF} method.
     *
     * @return a new position, or null if empty.
     * @throws PositionAveragingException if the centroid is within 43 km of the center of the Earth or cannot be
     *                                    converted to finite coordinates.
     */
    public ECEFPosition getCentroid() throws PositionAveragingException {
        if (isEmpty()) {
            return null;
        }
        // validates that the centroid is far enough from the center of the Earth
        centroidPosition();
        return new ECEFPosition(meanX, meanY, meanZ);
    }

    /**
     * Gets the weighted centroid of the positions, with latitude and longitude expressed in radians and height in
     * meters. Its height is below the positions, as described in {@link PositionAveragingMethod#ECEF}. This result is
     * exact, in the sense that it is the mean of the {@link PositionAveragingMethod#ECEF} method, within rounding error
     * except near the polar axis, as described in this class.
     *
     * @return a new position, or null if empty.
     * @throws PositionAveragingException if the centroid is within 43 km of the center of the Earth or cannot be
     *                                    converted to finite coordinates.
     */
    public NEDPosition getCentroidPosition() throws PositionAveragingException {
        return isEmpty() ? null : centroidPosition();
    }

    /**
     * Gets the covariance of the positions expressed in square meters in ECEF (x, y, z) axes. This result is exact,
     * within rounding error.
     *
     * @return a new exactly symmetric 3x3 matrix, or null if empty.
     */
    public Matrix getEcefCovariance() {
        if (isEmpty()) {
            return null;
        }
        final var scale = covarianceScale();
        return symmetric(scale * varianceX, scale * covarianceXY, scale * covarianceXZ, scale * varianceY,
                scale * covarianceYZ, scale * varianceZ);
    }

    /**
     * Gets the covariance of the positions expressed in square meters in the NED axes at
     * {@link #getCentroidPosition()}. This result is exact, within rounding error: it is the covariance of the
     * {@link PositionAveragingMethod#ECEF} method.
     *
     * @return a new 3x3 matrix, or null if empty.
     * @throws PositionAveragingException if the centroid is undefined, as in {@link #getCentroidPosition()}.
     */
    public Matrix getCentroidCovariance() throws PositionAveragingException {
        if (isEmpty()) {
            return null;
        }
        final var position = centroidPosition();
        final var covariance = getEcefCovariance();
        ECEFtoNEDPositionCovarianceConverter.convertCovarianceECEFtoNED(position.getLatitude(),
                position.getLongitude(), covariance, covariance);
        return covariance;
    }

    /**
     * Gets the mean of the n-vectors of the positions (Gade 2010), with the weighted mean height. This result is exact,
     * within rounding error: it is the mean of the {@link PositionAveragingMethod#N_VECTOR} method.
     *
     * @return a new position, or null if empty.
     * @throws PositionAveragingException if the mean resultant length of the n-vectors vanishes.
     */
    public NEDPosition getNVectorAveragePosition() throws PositionAveragingException {
        if (isEmpty()) {
            return null;
        }
        if (getMeanResultantLength() < MIN_MEAN_RESULTANT_LENGTH) {
            throw new PositionAveragingException("mean is undefined: positions cancel each other");
        }
        return new NEDPosition(Math.atan2(meanNVectorZ, Math.hypot(meanNVectorX, meanNVectorY)),
                Math.atan2(meanNVectorY, meanNVectorX), meanHeight);
    }

    /**
     * Gets the surface mean: latitude and longitude of the ECEF centroid and weighted mean height. Its latitude and
     * longitude approximate those of the {@link PositionAveragingMethod#GEODESIC} method with the accuracy given in the
     * description of this class, and are subject to the limit near the polar axis described there. Its height is exact,
     * within rounding error.
     *
     * @return a new position, or null if empty.
     * @throws PositionAveragingException if the centroid is undefined, as in {@link #getCentroidPosition()}.
     */
    public NEDPosition getAveragePosition() throws PositionAveragingException {
        if (isEmpty()) {
            return null;
        }
        final var position = centroidPosition();
        position.setHeight(meanHeight);
        return position;
    }

    /**
     * Gets the surface mean expressed in ECEF coordinates, in meters. It is {@link #getAveragePosition()} converted,
     * and it is approximate as that one, including the limit near the polar axis described in this class.
     *
     * @return a new position, or null if empty.
     * @throws PositionAveragingException if the centroid is undefined, as in {@link #getCentroidPosition()}.
     */
    public ECEFPosition getAverageEcefPosition() throws PositionAveragingException {
        if (isEmpty()) {
            return null;
        }
        final var result = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(getAveragePosition(), result);
        return result;
    }

    /**
     * Gets the covariance of the positions, expressed in square meters in the NED axes at
     * {@link #getAveragePosition()}. Its height variance is exact, within rounding error, and its horizontal terms
     * approximate those of the {@link PositionAveragingMethod#GEODESIC} method with the accuracy given in the
     * description of this class. The north-down and east-down terms are approximate too.
     *
     * @return a new exactly symmetric 3x3 matrix, or null if empty.
     * @throws PositionAveragingException if the centroid is undefined, as in {@link #getCentroidPosition()}.
     */
    public Matrix getCovariance() throws PositionAveragingException {
        if (isEmpty()) {
            return null;
        }
        final var position = centroidPosition();
        final var rotation = CoordinateTransformation.ecefToNedMatrix(position.getLatitude(), position.getLongitude());
        final var rotated = getEcefCovariance();
        ECEFtoNEDPositionCovarianceConverter.convertCovarianceECEFtoNED(position.getLatitude(),
                position.getLongitude(), rotated, rotated);

        final var scale = covarianceScale();
        final var heightCovariances = new double[]{
            scale * covarianceXHeight, scale * covarianceYHeight, scale * covarianceZHeight};
        // the down axis points against the height
        var northDown = 0.0;
        var eastDown = 0.0;
        for (var i = 0; i < COMPONENTS; i++) {
            northDown -= rotation.getElementAt(0, i) * heightCovariances[i];
            eastDown -= rotation.getElementAt(1, i) * heightCovariances[i];
        }

        return symmetric(rotated.getElementAt(0, 0), rotated.getElementAt(0, 1), northDown,
                rotated.getElementAt(1, 1), eastDown, scale * varianceHeight);
    }

    /**
     * Gets the covariance of the surface mean, expressed in square meters in the NED axes at
     * {@link #getAveragePosition()}. It is {@link #getCovariance()} multiplied by {@code sum(w^2) / W^2}
     * ({@code 1 / N} for unit weights), it is approximate as that one, and it is only valid for independent positions.
     *
     * @return a new 3x3 matrix, or null if empty.
     * @throws PositionAveragingException if the centroid is undefined, as in {@link #getCentroidPosition()}.
     */
    public Matrix getAverageCovariance() throws PositionAveragingException {
        return isEmpty() ? null : getCovariance().multiplyByScalarAndReturnNew(squaredWeightsRatio);
    }

    /**
     * Gets the surface mean together with the covariance of the positions, as given by {@link #getAveragePosition()}
     * and {@link #getCovariance()}, both approximate, with the accuracy and the limit near the polar axis described in
     * this class.
     *
     * @return a new value, or null if empty.
     * @throws PositionAveragingException if the centroid is undefined, as in {@link #getCentroidPosition()}.
     * @throws IllegalArgumentException   if the position or its covariance is not accepted by
     *                                    {@link PositionWithCovariance}, which only happens with unrealistic heights.
     */
    public PositionWithCovariance getPositionWithCovariance() throws PositionAveragingException {
        return isEmpty() ? null
                : new PositionWithCovariance(getAveragePosition(), getCovariance(), Geodesic.WGS84);
    }

    /**
     * Gets the surface mean together with its own covariance, as given by {@link #getAveragePosition()} and
     * {@link #getAverageCovariance()}, both approximate, with the accuracy and the limit near the polar axis described
     * in this class.
     *
     * @return a new value, or null if empty.
     * @throws PositionAveragingException if the centroid is undefined, as in {@link #getCentroidPosition()}.
     * @throws IllegalArgumentException   if the position or its covariance is not accepted by
     *                                    {@link PositionWithCovariance}, which only happens with unrealistic heights.
     */
    public PositionWithCovariance getPositionWithAverageCovariance() throws PositionAveragingException {
        return isEmpty() ? null
                : new PositionWithCovariance(getAveragePosition(), getAverageCovariance(), Geodesic.WGS84);
    }

    /**
     * Gets the factor turning the covariance of the positions into the covariance of their weighted mean.
     *
     * @return {@code sum(w^2) / W^2}, or 0 if empty.
     */
    double meanFactor() {
        return squaredWeightsRatio;
    }

    /**
     * Gets the divisor of the weighted sum of squares of the residuals.
     *
     * @return {@code W}, or {@code W - sum(w^2) / W} when covariances are unbiased, which is 0 if empty or if there is
     * only one position.
     */
    double normalization() {
        return unbiasedCovariance ? sumOfWeights * unbiasedRatio : sumOfWeights;
    }

    /**
     * Indicates whether all coordinates of a position are finite.
     *
     * @param position position to be checked.
     * @return true if all coordinates are finite.
     */
    private static boolean isFinite(final NEDPosition position) {
        return Double.isFinite(position.getLatitude()) && Double.isFinite(position.getLongitude())
                && Double.isFinite(position.getHeight());
    }

    /**
     * Checks that an accumulator is provided.
     *
     * @param other accumulator to be checked.
     * @throws IllegalArgumentException if it is null.
     */
    private static void checkNotNull(final PositionAccumulator other) {
        if (other == null) {
            throw new IllegalArgumentException("other cannot be null");
        }
    }

    /**
     * Checks that a weight is valid.
     *
     * @param weight weight to be checked.
     * @throws IllegalArgumentException if it is negative or not finite.
     */
    private static void checkWeight(final double weight) {
        if (!Double.isFinite(weight) || weight < 0.0) {
            throw new IllegalArgumentException("weight must be finite and non-negative");
        }
    }

    /**
     * Adds two sums of weights.
     *
     * @param first  first sum.
     * @param second second sum.
     * @return the total.
     * @throws IllegalArgumentException if the total is not finite.
     */
    private static double finiteSum(final double first, final double second) {
        final var result = first + second;
        if (!Double.isFinite(result)) {
            throw new IllegalArgumentException("sum of weights must be finite");
        }
        return result;
    }

    /**
     * Builds a symmetric 3x3 matrix from its six unique elements.
     *
     * @param m00 element of the first row and column.
     * @param m01 element of the first row and second column.
     * @param m02 element of the first row and third column.
     * @param m11 element of the second row and column.
     * @param m12 element of the second row and third column.
     * @param m22 element of the third row and column.
     * @return a new matrix.
     */
    private static Matrix symmetric(final double m00, final double m01, final double m02, final double m11,
                                    final double m12, final double m22) {
        final var result = Matrix.diagonal(new double[]{m00, m11, m22});
        result.setElementAt(0, 1, m01);
        result.setElementAt(1, 0, m01);
        result.setElementAt(0, 2, m02);
        result.setElementAt(2, 0, m02);
        result.setElementAt(1, 2, m12);
        result.setElementAt(2, 1, m12);
        return result;
    }

    /**
     * Updates the running moments with one position (Welford 1962; West 1979). With {@code d = x - m} the offset from
     * the mean before the update, {@code beta = w / (W + w)} and {@code alpha = 1 - beta}, the mean becomes
     * {@code m + beta d} and the population covariance {@code alpha (C + beta d d')}.
     *
     * @param ecefPosition position in ECEF coordinates.
     * @param nedPosition  the same position as latitude, longitude and height.
     * @param weight       its weight, which is ignored when zero.
     * @throws IllegalArgumentException if the sum of weights is no longer finite.
     */
    private void accumulate(final ECEFPosition ecefPosition, final NEDPosition nedPosition, final double weight) {
        if (weight == 0.0) {
            return;
        }

        final var total = finiteSum(sumOfWeights, weight);
        final var alpha = sumOfWeights / total;
        final var beta = weight / total;

        final var dx = ecefPosition.getX() - meanX;
        final var dy = ecefPosition.getY() - meanY;
        final var dz = ecefPosition.getZ() - meanZ;
        final var dh = nedPosition.getHeight() - meanHeight;

        varianceX = alpha * (varianceX + beta * dx * dx);
        covarianceXY = alpha * (covarianceXY + beta * dx * dy);
        covarianceXZ = alpha * (covarianceXZ + beta * dx * dz);
        varianceY = alpha * (varianceY + beta * dy * dy);
        covarianceYZ = alpha * (covarianceYZ + beta * dy * dz);
        varianceZ = alpha * (varianceZ + beta * dz * dz);
        varianceHeight = alpha * (varianceHeight + beta * dh * dh);
        covarianceXHeight = alpha * (covarianceXHeight + beta * dx * dh);
        covarianceYHeight = alpha * (covarianceYHeight + beta * dy * dh);
        covarianceZHeight = alpha * (covarianceZHeight + beta * dz * dh);

        meanX += beta * dx;
        meanY += beta * dy;
        meanZ += beta * dz;
        meanHeight += beta * dh;

        final var latitude = nedPosition.getLatitude();
        final var longitude = nedPosition.getLongitude();
        final var cosLatitude = Math.cos(latitude);
        meanNVectorX += beta * (cosLatitude * Math.cos(longitude) - meanNVectorX);
        meanNVectorY += beta * (cosLatitude * Math.sin(longitude) - meanNVectorY);
        meanNVectorZ += beta * (Math.sin(latitude) - meanNVectorZ);

        squaredWeightsRatio = alpha * alpha * squaredWeightsRatio + beta * beta;
        unbiasedRatio = alpha * alpha * unbiasedRatio + 2.0 * alpha * beta;
        sumOfWeights = total;
        count++;
    }

    /**
     * Gets the factor turning the population covariance into the requested one.
     *
     * @return {@code W / D}, where {@code D} is the normalization, or 0 if the covariance is undefined.
     */
    private double covarianceScale() {
        if (count <= 1) {
            return 0.0;
        }
        if (!unbiasedCovariance) {
            return 1.0;
        }
        return unbiasedRatio > 0.0 ? 1.0 / unbiasedRatio : 0.0;
    }

    /**
     * Converts the centroid into latitude, longitude and height.
     *
     * @return a new position.
     * @throws PositionAveragingException if the centroid is within 43 km of the center of the Earth or cannot be
     *                                    converted to finite coordinates.
     */
    private NEDPosition centroidPosition() throws PositionAveragingException {
        final var centroid = new ECEFPosition(meanX, meanY, meanZ);
        final var result = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(centroid, result);
        if (centroid.getNorm() < ECEFtoNEDPositionConverter.MIN_DISTANCE_TO_EARTH_CENTER || !isFinite(result)) {
            throw new PositionAveragingException("mean is undefined: centroid is too close to the center of the Earth");
        }
        return result;
    }
}
