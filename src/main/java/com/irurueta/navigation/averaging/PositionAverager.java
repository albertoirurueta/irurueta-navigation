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
import com.irurueta.algebra.NonSymmetricPositiveDefiniteMatrixException;
import com.irurueta.navigation.Accuracy2D;
import com.irurueta.navigation.Accuracy3D;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionCovarianceConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionCovarianceConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.stream.Stream;

/**
 * Computes the average of several positions, expressed as latitude, longitude and height, with optional weights.
 *
 * <p>
 * Three strategies are available, selected with {@link #setMethod(PositionAveragingMethod)}:
 * <ul>
 *     <li>
 *         {@link PositionAveragingMethod#ECEF}: weighted centroid of the Cartesian ECEF positions. The centroid of
 *         points on a curved surface is below the surface, so its height is biased by approximately
 *         {@code -(sigmaN^2 + sigmaE^2) / (2 R)}, where {@code sigmaN} and {@code sigmaE} are the north and east
 *         standard deviations of the positions and {@code R} is the radius of the Earth.
 *     </li>
 *     <li>
 *         {@link PositionAveragingMethod#N_VECTOR}: direction of the weighted sum of the unit normals to the ellipsoid
 *         (n-vectors), which gives latitude and longitude of the mean in closed form. On the ellipsoid this averages
 *         the normals. The height is the weighted mean of the heights.
 *     </li>
 *     <li>
 *         {@link PositionAveragingMethod#GEODESIC} (default): the point of the ellipsoid minimizing the weighted sum of
 *         squared geodesic distances to the positions, found iteratively starting at the n-vector mean. The height is
 *         the weighted mean of the heights. On a sphere, this mean is unique when all positions with non-zero weight
 *         lie in a closed hemisphere and at least one of them is interior to it (Buss and Fillmore 2001, Theorem 1),
 *         which on the ellipsoid is an approximation. A {@link #getMaxDistance()} below a quarter of a great circle,
 *         about 10000 km, shows that the positions lie in the hemisphere centered at the mean (Pennec 2006, section
 *         4.6). This check is sufficient but not necessary.
 *     </li>
 * </ul>
 *
 * <p>
 * The covariance is a 3x3 matrix expressed in square meters in the local NED (north, east, down) axes at the mean
 * position. Horizontal residuals of the {@code N_VECTOR} and {@code GEODESIC} methods are distances on the ellipsoid,
 * at zero height. At the mean height {@code h} the true distances are larger by a factor of about {@code 1 + h / R}.
 *
 * <p>
 * Conversions to and from ECEF coordinates use the WGS84 ellipsoid. When a different {@link Geodesic} is set,
 * geodesic means, residuals, distances and radii of curvature use its ellipsoid, and only the ECEF inputs and outputs
 * (including the whole {@code ECEF} method, except for the maximum distance and the curvilinear covariance) remain
 * WGS84.
 *
 * <p>
 * Positions with zero weight do not affect any result. When only one position has a non-zero weight, the mean is an
 * exact copy of it, the covariances are zero and no iterations are needed.
 *
 * <p>
 * All results are computed by {@link #estimate()}. They are not available before the first successful estimation,
 * nor after a failed one. Changing a setting keeps the last results until the next estimation.
 * This class is not thread safe.
 *
 * <p>
 * <b>Sources:</b>
 * <ul>
 *     <li>
 *         K. Gade, "A Non-singular Horizontal Position Representation", <i>The Journal of Navigation</i>, vol. 63,
 *         no. 3, pp. 395-417, 2010, section 5.3.6, equation (17), where it is stated for a spherical Earth.
 *     </li>
 *     <li>
 *         S. R. Buss and J. P. Fillmore, "Spherical averages and applications to spherical splines and interpolation",
 *         <i>ACM Transactions on Graphics</i>, vol. 20, no. 2, pp. 95-126, 2001, section 3, Algorithm A1 (tangent
 *         plane average, with linear convergence) and Theorem 1 (uniqueness of the mean).
 *     </li>
 *     <li>
 *         X. Pennec, "Intrinsic Statistics on Riemannian Manifolds: Basic Tools for Geometric Measurements",
 *         <i>Journal of Mathematical Imaging and Vision</i>, vol. 25, no. 1, pp. 127-154, 2006, section 4.6
 *         (Gauss-Newton iteration and distance check) and Definition 6 in section 5 (covariance in the tangent space).
 *     </li>
 *     <li>
 *         P. D. Groves, <i>Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems</i>, 2nd ed.,
 *         2013, equations (2.105) (meridian radius of curvature) and (2.106) (transverse radius of curvature).
 *     </li>
 *     <li>
 *         K. V. Mardia and P. E. Jupp, <i>Directional Statistics</i>, Wiley, 2000.
 *     </li>
 * </ul>
 */
public class PositionAverager {

    /**
     * Default averaging method.
     */
    public static final PositionAveragingMethod DEFAULT_METHOD = PositionAveragingMethod.GEODESIC;

    /**
     * Default tolerance of the {@link PositionAveragingMethod#GEODESIC} method, expressed in meters (m).
     */
    public static final double DEFAULT_TOLERANCE = 1e-6;

    /**
     * Default maximum number of iterations of the {@link PositionAveragingMethod#GEODESIC} method.
     */
    public static final int DEFAULT_MAX_ITERATIONS = 100;

    /**
     * Mean resultant length of the n-vectors below which the mean is considered undefined.
     */
    private static final double MIN_MEAN_RESULTANT_LENGTH = 1e-12;

    /**
     * Cosine of latitude below which a position is considered to be at a pole.
     */
    private static final double MIN_COS_LATITUDE = 1e-12;

    /**
     * Number of components of a position.
     */
    private static final int COMPONENTS = 3;

    /**
     * Copies of the positions to be averaged, or null if not set.
     */
    private List<NEDPosition> positions;

    /**
     * Weights of the positions, or null to use unit weights.
     */
    private double[] weights;

    /**
     * Averaging method.
     */
    private PositionAveragingMethod method;

    /**
     * Ellipsoid used to solve geodesic problems.
     */
    private Geodesic geodesic;

    /**
     * Tolerance of the geodesic method, expressed in meters (m).
     */
    private double tolerance;

    /**
     * Maximum number of iterations of the geodesic method.
     */
    private int maxIterations;

    /**
     * Indicates whether the unbiased normalization is used in covariances.
     */
    private boolean unbiasedCovariance;

    /**
     * Results of the last successful estimation, or null if there are none.
     */
    private Result result;

    /**
     * Constructor. Sets the default settings: {@link #DEFAULT_METHOD}, the WGS84 ellipsoid,
     * {@link #DEFAULT_TOLERANCE}, {@link #DEFAULT_MAX_ITERATIONS} and unbiased covariances.
     */
    public PositionAverager() {
        method = DEFAULT_METHOD;
        geodesic = Geodesic.WGS84;
        tolerance = DEFAULT_TOLERANCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
        unbiasedCovariance = true;
    }

    /**
     * Creates a builder of position averagers.
     *
     * @return a new builder.
     */
    public static Builder builder() {
        return new Builder();
    }

    /**
     * Gets the positions to be averaged.
     *
     * @return copies of the positions to be averaged, or null if not set.
     */
    public List<NEDPosition> getPositions() {
        return positions != null ? positions.stream().map(NEDPosition::new).toList() : null;
    }

    /**
     * Sets the positions to be averaged. Latitudes and longitudes are expressed in radians and heights in meters.
     * Positions are copied.
     *
     * @param positions positions to be averaged.
     * @throws IllegalArgumentException if the list is null or empty, contains a null element, a coordinate is not
     *                                  finite, a latitude is outside [-PI/2, PI/2], or weights are set and their
     *                                  length differs from the number of positions.
     */
    public void setPositions(final List<NEDPosition> positions) {
        if (positions == null || positions.isEmpty()) {
            throw new IllegalArgumentException("positions cannot be null nor empty");
        }

        final var copies = new ArrayList<NEDPosition>(positions.size());
        for (final var position : positions) {
            if (position == null) {
                throw new IllegalArgumentException("positions cannot contain null elements");
            }
            if (!isFinite(position)) {
                throw new IllegalArgumentException("positions must have finite coordinates");
            }
            if (Math.abs(position.getLatitude()) > Math.PI / 2.0) {
                throw new IllegalArgumentException("latitude of positions must be within [-PI/2, PI/2]");
            }
            copies.add(new NEDPosition(position));
        }

        if (weights != null && weights.length != copies.size()) {
            throw new IllegalArgumentException("number of positions must match the number of weights");
        }
        this.positions = copies;
    }

    /**
     * Sets the positions to be averaged from ECEF coordinates expressed in meters, which are converted using the WGS84
     * ellipsoid. It replaces any position previously set.
     *
     * @param positions ECEF positions to be averaged.
     * @throws IllegalArgumentException if the list is null or empty, contains a null element, a position is within
     *                                  43 km of the center of the Earth or cannot be converted to finite coordinates,
     *                                  or weights are set and their length differs from the number of positions.
     */
    public void setEcefPositions(final List<ECEFPosition> positions) {
        if (positions == null || positions.stream().anyMatch(Objects::isNull)) {
            throw new IllegalArgumentException("positions cannot be null nor contain null elements");
        }

        final var converted = new ArrayList<NEDPosition>(positions.size());
        for (final var position : positions) {
            if (Double.isNaN(position.getNorm())
                    || position.getNorm() < ECEFtoNEDPositionConverter.MIN_DISTANCE_TO_EARTH_CENTER) {
                throw new IllegalArgumentException("positions cannot be within 43 km of the center of the Earth");
            }
            final var nedPosition = new NEDPosition();
            ECEFtoNEDPositionConverter.convertECEFtoNED(position, nedPosition);
            converted.add(nedPosition);
        }
        setPositions(converted);
    }

    /**
     * Gets the weights of the positions.
     *
     * @return a copy of the weights, or null if unit weights are used.
     */
    public double[] getWeights() {
        return weights != null ? weights.clone() : null;
    }

    /**
     * Sets the weights of the positions. Only their ratios matter. Weights are copied.
     *
     * @param weights weights of the positions, or null to use unit weights.
     * @throws IllegalArgumentException if a weight is negative or not finite, the sum of weights is not positive and
     *                                  finite, or positions are set and their number differs from the length of the
     *                                  weights.
     */
    public void setWeights(final double[] weights) {
        if (weights == null) {
            this.weights = null;
            return;
        }

        var sum = 0.0;
        for (final var weight : weights) {
            if (!Double.isFinite(weight) || weight < 0.0) {
                throw new IllegalArgumentException("weights must be finite and non-negative");
            }
            sum += weight;
        }
        if (!Double.isFinite(sum) || sum <= 0.0) {
            throw new IllegalArgumentException("sum of weights must be finite and positive");
        }
        if (positions != null && positions.size() != weights.length) {
            throw new IllegalArgumentException("number of weights must match the number of positions");
        }
        this.weights = weights.clone();
    }

    /**
     * Gets the averaging method.
     *
     * @return the averaging method.
     */
    public PositionAveragingMethod getMethod() {
        return method;
    }

    /**
     * Sets the averaging method.
     *
     * @param method averaging method.
     * @throws IllegalArgumentException if the method is null.
     */
    public void setMethod(final PositionAveragingMethod method) {
        if (method == null) {
            throw new IllegalArgumentException("method cannot be null");
        }
        this.method = method;
    }

    /**
     * Gets the ellipsoid used to solve geodesic problems.
     *
     * @return the ellipsoid used to solve geodesic problems.
     */
    public Geodesic getGeodesic() {
        return geodesic;
    }

    /**
     * Sets the ellipsoid used to solve geodesic problems. ECEF conversions always use WGS84.
     *
     * @param geodesic ellipsoid used to solve geodesic problems.
     * @throws IllegalArgumentException if the geodesic is null.
     */
    public void setGeodesic(final Geodesic geodesic) {
        if (geodesic == null) {
            throw new IllegalArgumentException("geodesic cannot be null");
        }
        this.geodesic = geodesic;
    }

    /**
     * Gets the tolerance of the {@link PositionAveragingMethod#GEODESIC} method.
     *
     * @return the tolerance expressed in meters (m).
     */
    public double getTolerance() {
        return tolerance;
    }

    /**
     * Sets the tolerance of the {@link PositionAveragingMethod#GEODESIC} method. Iterations stop when the weighted mean
     * of the horizontal (north and east) residuals is shorter than this value.
     *
     * @param tolerance tolerance expressed in meters (m).
     * @throws IllegalArgumentException if the tolerance is not finite and positive.
     */
    public void setTolerance(final double tolerance) {
        if (!Double.isFinite(tolerance) || tolerance <= 0.0) {
            throw new IllegalArgumentException("tolerance must be finite and positive");
        }
        this.tolerance = tolerance;
    }

    /**
     * Gets the maximum number of iterations of the {@link PositionAveragingMethod#GEODESIC} method.
     *
     * @return the maximum number of iterations.
     */
    public int getMaxIterations() {
        return maxIterations;
    }

    /**
     * Sets the maximum number of iterations of the {@link PositionAveragingMethod#GEODESIC} method, where one iteration
     * is one evaluation of the mean of the residuals.
     *
     * @param maxIterations maximum number of iterations.
     * @throws IllegalArgumentException if the value is not positive.
     */
    public void setMaxIterations(final int maxIterations) {
        if (maxIterations <= 0) {
            throw new IllegalArgumentException("maxIterations must be positive");
        }
        this.maxIterations = maxIterations;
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
     * {@code W}, where {@code W} is the sum of the weights.
     *
     * @param unbiasedCovariance true for the unbiased normalization, false for the population one.
     */
    public void setUnbiasedCovariance(final boolean unbiasedCovariance) {
        this.unbiasedCovariance = unbiasedCovariance;
    }

    /**
     * Indicates whether an estimation can be computed, which requires positions to be set.
     *
     * @return true if positions have been set, false otherwise.
     */
    public boolean isReady() {
        return positions != null;
    }

    /**
     * Computes the average position and its covariance with the current settings. Previous results are discarded, so a
     * failure leaves no results.
     *
     * @throws NotReadyException          if positions have not been set.
     * @throws PositionAveragingException if the mean is undefined (the centroid of the {@code ECEF} method is within
     *                                    43 km of the center of the Earth or cannot be converted to finite coordinates,
     *                                    or the mean resultant length of the n-vectors of the other methods vanishes),
     *                                    or if the {@code GEODESIC} method does not converge within the maximum number
     *                                    of iterations.
     */
    public void estimate() throws NotReadyException, PositionAveragingException {
        if (!isReady()) {
            throw new NotReadyException("positions have not been set");
        }
        result = null;

        final var samples = effectiveSamples();
        if (samples.positions().size() == 1) {
            result = estimateSingle(samples);
            return;
        }

        result = switch (method) {
            case ECEF -> estimateEcef(samples);
            case N_VECTOR -> estimateNVector(samples);
            case GEODESIC -> estimateGeodesic(samples);
        };
    }

    /**
     * Gets the average position, with latitude and longitude expressed in radians and height in meters.
     *
     * @return a new instance containing the average position, or null if not available.
     */
    public NEDPosition getAveragePosition() {
        return result != null ? new NEDPosition(result.position()) : null;
    }

    /**
     * Gets the average position, with latitude and longitude expressed in radians and height in meters.
     *
     * @param result instance where the average position is stored, which is not modified if not available.
     * @return true if the average position was available, false otherwise.
     */
    public boolean getAveragePosition(final NEDPosition result) {
        if (this.result == null) {
            return false;
        }
        result.copyFrom(this.result.position());
        return true;
    }

    /**
     * Gets the average position expressed in ECEF coordinates, in meters.
     *
     * @return a new instance containing the average position, or null if not available.
     */
    public ECEFPosition getAverageEcefPosition() {
        return result != null ? new ECEFPosition(result.ecefPosition()) : null;
    }

    /**
     * Gets the average position expressed in ECEF coordinates, in meters.
     *
     * @param result instance where the average position is stored, which is not modified if not available.
     * @return true if the average position was available, false otherwise.
     */
    public boolean getAverageEcefPosition(final ECEFPosition result) {
        if (this.result == null) {
            return false;
        }
        result.copyFrom(this.result.ecefPosition());
        return true;
    }

    /**
     * Gets the mean resultant length of the n-vectors of the positions, within [0, 1]. It is close to 1 for clustered
     * positions and close to 0 when the mean is ill-defined.
     *
     * @return the mean resultant length, or NaN if not available.
     */
    public double getMeanResultantLength() {
        return result != null ? result.meanResultantLength() : Double.NaN;
    }

    /**
     * Gets the number of iterations of the last estimation.
     *
     * @return the number of iterations, which is 0 if not available, for methods other than
     * {@link PositionAveragingMethod#GEODESIC} and when there is only one effective position.
     */
    public int getIterations() {
        return result != null ? result.iterations() : 0;
    }

    /**
     * Gets the largest geodesic distance, on the surface of the ellipsoid, from the average position to any position
     * with non-zero weight.
     *
     * @return the distance expressed in meters (m), or NaN if not available.
     */
    public double getMaxDistance() {
        return result != null ? result.maxDistance() : Double.NaN;
    }

    /**
     * Gets the largest geodesic distance, on the surface of the ellipsoid, from the average position to any position
     * with non-zero weight.
     *
     * @return a new distance expressed in meters, or null if not available.
     */
    public Distance getMaxDistanceAsDistance() {
        return result != null ? new Distance(result.maxDistance(), DistanceUnit.METER) : null;
    }

    /**
     * Gets the covariance of the positions, expressed in square meters in the NED axes at the average position.
     *
     * <p>
     * For the {@code N_VECTOR} and {@code GEODESIC} methods it is the covariance in the tangent space at the mean
     * (Pennec 2006, Definition 6), whose residuals are north and east geodesic offsets and the down offsets of the
     * heights. It is not centered again, so for {@code N_VECTOR}, whose horizontal residuals do not necessarily average
     * to zero, it is the second moment about the reported mean. For the {@code ECEF} method it is the covariance of the
     * centered ECEF residuals rotated into the NED axes.
     *
     * @return a new 3x3 matrix, or null if not available.
     */
    public Matrix getCovariance() {
        return result != null ? new Matrix(result.covariance()) : null;
    }

    /**
     * Gets the covariance of the positions, as described in {@link #getCovariance()}.
     *
     * @param result instance where the covariance is stored, which is resized if needed and is not modified if not
     *               available.
     * @return true if the covariance was available, false otherwise.
     */
    public boolean getCovariance(final Matrix result) {
        if (this.result == null) {
            return false;
        }
        result.copyFrom(this.result.covariance());
        return true;
    }

    /**
     * Gets the covariance of the positions expressed in square meters in ECEF (x, y, z) axes. It is
     * {@link #getCovariance()} rotated from the NED axes at the average position.
     *
     * @return a new 3x3 matrix, or null if not available.
     */
    public Matrix getEcefCovariance() {
        if (result == null) {
            return null;
        }
        final var position = result.position();
        final var covariance = new Matrix(result.covariance());
        NEDtoECEFPositionCovarianceConverter.convertCovarianceNEDtoECEF(position.getLatitude(),
                position.getLongitude(), covariance, covariance);
        return covariance;
    }

    /**
     * Gets the covariance of the average position, expressed in square meters in the NED axes at the average position.
     * It is the covariance of the positions multiplied by {@code sum(w^2) / W^2} ({@code 1 / N} for unit weights), and
     * it is only valid for independent positions.
     *
     * @return a new 3x3 matrix, or null if not available.
     */
    public Matrix getAverageCovariance() {
        return result != null ? result.covariance().multiplyByScalarAndReturnNew(result.meanFactor()) : null;
    }

    /**
     * Gets the covariance of the positions expressed in latitude, longitude and height, in this order, with variances
     * in (rad^2, rad^2, m^2). Latitude and longitude are in radians and height in meters, positive upwards. It is
     * obtained from the NED covariance using the meridian and transverse radii of curvature at the average
     * position (Groves 2013, equations (2.105) and (2.106)) and the average height, using the ellipsoid set when the
     * estimation was computed.
     *
     * @return a new 3x3 matrix, or null if not available.
     * @throws PositionAveragingException if the average position is at a pole, where the longitude is undefined.
     */
    public Matrix getCurvilinearCovariance() throws PositionAveragingException {
        if (result == null) {
            return null;
        }

        final var position = result.position();
        final var latitude = position.getLatitude();
        final var cosLatitude = Math.cos(latitude);
        if (cosLatitude < MIN_COS_LATITUDE) {
            throw new PositionAveragingException("longitude variance is undefined at a pole");
        }

        final var flattening = result.geodesic().getFlattening();
        final var squaredEccentricity = flattening * (2.0 - flattening);
        final var sinLatitude = Math.sin(latitude);
        final var denominator = 1.0 - squaredEccentricity * sinLatitude * sinLatitude;
        final var transverseRadius = result.geodesic().getMajorRadius() / Math.sqrt(denominator);
        final var meridianRadius = transverseRadius * (1.0 - squaredEccentricity) / denominator;

        final var height = position.getHeight();
        final var scale = new double[]{
            1.0 / (meridianRadius + height), 1.0 / ((transverseRadius + height) * cosLatitude), -1.0};

        final var covariance = new Matrix(result.covariance());
        for (var row = 0; row < COMPONENTS; row++) {
            for (var column = 0; column < COMPONENTS; column++) {
                // the factor is computed first, so that the result is exactly symmetric
                final var factor = scale[row] * scale[column];
                covariance.setElementAt(row, column, covariance.getElementAt(row, column) * factor);
            }
        }
        return covariance;
    }

    /**
     * Gets the 3D accuracy of the positions obtained from {@link #getCovariance()}. A singular covariance (for example
     * when all positions have the same height, or there are too few of them) gives a smallest accuracy of 0.
     *
     * @return a new accuracy, or null if not available.
     * @throws NonSymmetricPositiveDefiniteMatrixException if the covariance is not symmetric and positive
     *                                                     semi-definite.
     */
    public Accuracy3D getAccuracy3D() throws NonSymmetricPositiveDefiniteMatrixException {
        // the accuracy keeps and exposes the matrix it is given, so it receives a copy
        return result != null ? new Accuracy3D(new Matrix(result.covariance())) : null;
    }

    /**
     * Gets the horizontal accuracy of the positions obtained from the north and east block of
     * {@link #getCovariance()}. A singular covariance gives a smallest accuracy of 0.
     *
     * @return a new accuracy, or null if not available.
     * @throws NonSymmetricPositiveDefiniteMatrixException if the covariance is not symmetric and positive
     *                                                     semi-definite.
     */
    public Accuracy2D getHorizontalAccuracy() throws NonSymmetricPositiveDefiniteMatrixException {
        return result != null ? new Accuracy2D(result.covariance().getSubmatrix(0, 0, 1, 1)) : null;
    }

    /**
     * Gets the average position together with the covariance of the positions, as given by {@link #getCovariance()}.
     * Its confidence regions answer the question "is this position consistent with the cloud of positions?".
     *
     * <p>
     * The value has NED axes at the average position and the ellipsoid used in the estimation. For the {@code ECEF}
     * method, whose covariance comes from Cartesian residuals, call {@link PositionWithCovariance#toEcef()} before
     * testing distant positions, so that their residuals are also Cartesian.
     *
     * @return a new value, or null if not available.
     * @throws IllegalArgumentException if the average position or its covariance is not accepted by
     *                                  {@link PositionWithCovariance}, which only happens with unrealistic heights,
     *                                  such as those placing the average position within 43 km of the center of the
     *                                  Earth.
     */
    public PositionWithCovariance getPositionWithCovariance() {
        return result != null
                ? new PositionWithCovariance(result.position(), result.covariance(), result.geodesic()) : null;
    }

    /**
     * Gets the average position together with its own covariance, as given by {@link #getAverageCovariance()}, which is
     * only valid for independent positions. Its confidence regions answer the question "is this position consistent
     * with the estimated average?".
     *
     * <p>
     * The value has NED axes at the average position and the ellipsoid used in the estimation. For the {@code ECEF}
     * method, whose covariance comes from Cartesian residuals, call {@link PositionWithCovariance#toEcef()} before
     * testing distant positions, so that their residuals are also Cartesian.
     *
     * @return a new value, or null if not available.
     * @throws IllegalArgumentException if the average position or its covariance is not accepted by
     *                                  {@link PositionWithCovariance}, which only happens with unrealistic heights,
     *                                  such as those placing the average position within 43 km of the center of the
     *                                  Earth.
     */
    public PositionWithCovariance getPositionWithAverageCovariance() {
        return result != null
                ? new PositionWithCovariance(result.position(), getAverageCovariance(), result.geodesic()) : null;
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
     * Gets the positions with non-zero weight, together with their weights normalized to add up to one, which prevents
     * overflows with large weights.
     *
     * @return the positions taking part in the estimation.
     */
    private Samples effectiveSamples() {
        var total = 0.0;
        for (var i = 0; i < positions.size(); i++) {
            total += weightAt(i);
        }

        final var effectivePositions = new ArrayList<NEDPosition>(positions.size());
        final var normalized = new double[positions.size()];
        for (var i = 0; i < positions.size(); i++) {
            final var weight = weightAt(i) / total;
            if (weight > 0.0) {
                normalized[effectivePositions.size()] = weight;
                effectivePositions.add(positions.get(i));
            }
        }
        return new Samples(effectivePositions, Arrays.copyOf(normalized, effectivePositions.size()));
    }

    /**
     * Gets the weight of a position.
     *
     * @param index index of the position.
     * @return its weight.
     */
    private double weightAt(final int index) {
        return weights != null ? weights[index] : 1.0;
    }

    /**
     * Computes the results when there is only one effective position.
     *
     * @param samples the only position.
     * @return the results.
     */
    private Result estimateSingle(final Samples samples) {
        final var position = new NEDPosition(samples.positions().getFirst());
        return new Result(position, toEcef(position), Matrix.diagonal(new double[COMPONENTS]), 1.0, 0.0, 0,
                1.0, geodesic);
    }

    /**
     * Computes the results with the Euclidean mean in ECEF coordinates.
     *
     * @param samples positions to be averaged.
     * @return the results.
     * @throws PositionAveragingException if the centroid is too close to the center of the Earth.
     */
    private Result estimateEcef(final Samples samples) throws PositionAveragingException {
        final var size = samples.positions().size();
        final var x = new double[size];
        final var y = new double[size];
        final var z = new double[size];
        final var ecefPosition = new ECEFPosition();
        for (var i = 0; i < size; i++) {
            NEDtoECEFPositionConverter.convertNEDtoECEF(samples.positions().get(i), ecefPosition);
            x[i] = ecefPosition.getX();
            y[i] = ecefPosition.getY();
            z[i] = ecefPosition.getZ();
        }

        final var sampleWeights = samples.weights();
        final var centroid = new ECEFPosition(WeightedStatistics.mean(x, sampleWeights),
                WeightedStatistics.mean(y, sampleWeights), WeightedStatistics.mean(z, sampleWeights));
        final var mean = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(centroid, mean);
        if (centroid.getNorm() < ECEFtoNEDPositionConverter.MIN_DISTANCE_TO_EARTH_CENTER || !isFinite(mean)) {
            throw new PositionAveragingException("mean is undefined: centroid is too close to the center of the Earth");
        }

        for (var i = 0; i < size; i++) {
            x[i] -= centroid.getX();
            y[i] -= centroid.getY();
            z[i] -= centroid.getZ();
        }
        final var covariance = WeightedStatistics.covariance(x, y, z, sampleWeights, unbiasedCovariance);
        ECEFtoNEDPositionCovarianceConverter.convertCovarianceECEFtoNED(mean.getLatitude(), mean.getLongitude(),
                covariance, covariance);

        final var maxDistance = residuals(mean, samples.positions(), new double[size], new double[size]);
        return new Result(mean, centroid, covariance, meanResultantLength(nVectorSum(samples)), maxDistance, 0,
                WeightedStatistics.meanFactor(sampleWeights), geodesic);
    }

    /**
     * Computes the results with the mean of n-vectors.
     *
     * @param samples positions to be averaged.
     * @return the results.
     * @throws PositionAveragingException if the mean is undefined.
     */
    private Result estimateNVector(final Samples samples) throws PositionAveragingException {
        final var sum = nVectorSum(samples);
        final var mean = nVectorMean(samples, sum);
        final var size = samples.positions().size();
        final var north = new double[size];
        final var east = new double[size];
        final var maxDistance = residuals(mean, samples.positions(), north, east);
        return surfaceResult(samples, mean, north, east, meanResultantLength(sum), maxDistance, 0);
    }

    /**
     * Computes the results with the geodesic mean, using Algorithm A1 of Buss and Fillmore.
     *
     * @param samples positions to be averaged.
     * @return the results.
     * @throws PositionAveragingException if the mean is undefined or iterations do not converge.
     */
    private Result estimateGeodesic(final Samples samples) throws PositionAveragingException {
        final var sum = nVectorSum(samples);
        final var mean = nVectorMean(samples, sum);
        final var size = samples.positions().size();
        final var north = new double[size];
        final var east = new double[size];
        for (var i = 1; i <= maxIterations; i++) {
            final var maxDistance = residuals(mean, samples.positions(), north, east);
            final var meanNorth = WeightedStatistics.mean(north, samples.weights());
            final var meanEast = WeightedStatistics.mean(east, samples.weights());
            final var step = Math.hypot(meanNorth, meanEast);
            if (step < tolerance) {
                return surfaceResult(samples, mean, north, east, meanResultantLength(sum), maxDistance, i);
            }

            final var destination = geodesic.destination(mean.getLatitude(), mean.getLongitude(),
                    Math.atan2(meanEast, meanNorth), step);
            mean.setLatitude(destination.getEndLatitude());
            mean.setLongitude(destination.getEndLongitude());
        }
        throw new PositionAveragingException("geodesic mean did not converge");
    }

    /**
     * Computes the weighted sum of the n-vectors, the unit normals to the ellipsoid at each position.
     *
     * @param samples positions with weights adding up to one.
     * @return the three components of the sum.
     */
    private static double[] nVectorSum(final Samples samples) {
        final var sum = new double[COMPONENTS];
        for (var i = 0; i < samples.positions().size(); i++) {
            final var position = samples.positions().get(i);
            final var weight = samples.weights()[i];
            final var cosLatitude = Math.cos(position.getLatitude());
            sum[0] += weight * cosLatitude * Math.cos(position.getLongitude());
            sum[1] += weight * cosLatitude * Math.sin(position.getLongitude());
            sum[2] += weight * Math.sin(position.getLatitude());
        }
        return sum;
    }

    /**
     * Computes the mean resultant length of the n-vectors.
     *
     * @param sum weighted sum of the n-vectors, with weights adding up to one.
     * @return the length of the sum, not larger than one.
     */
    private static double meanResultantLength(final double[] sum) {
        return Math.min(1.0, Math.hypot(Math.hypot(sum[0], sum[1]), sum[2]));
    }

    /**
     * Computes the mean position from the n-vectors (Gade 2010, equation (17)), with the weighted mean height.
     *
     * @param samples positions to be averaged.
     * @param sum     weighted sum of their n-vectors.
     * @return the mean position.
     * @throws PositionAveragingException if the mean resultant length vanishes.
     */
    private static NEDPosition nVectorMean(final Samples samples, final double[] sum)
            throws PositionAveragingException {
        if (meanResultantLength(sum) < MIN_MEAN_RESULTANT_LENGTH) {
            throw new PositionAveragingException("mean is undefined: positions cancel each other");
        }

        final var heights = samples.positions().stream().mapToDouble(NEDPosition::getHeight).toArray();
        return new NEDPosition(Math.atan2(sum[2], Math.hypot(sum[0], sum[1])), Math.atan2(sum[1], sum[0]),
                WeightedStatistics.mean(heights, samples.weights()));
    }

    /**
     * Computes the north and east offsets of positions from a mean position, along geodesics of the ellipsoid.
     *
     * @param mean    position where the tangent space is located.
     * @param samples positions whose offsets are computed.
     * @param north   array where north offsets in meters are stored.
     * @param east    array where east offsets in meters are stored.
     * @return the largest geodesic distance from the mean, in meters.
     */
    private double residuals(final NEDPosition mean, final List<NEDPosition> samples, final double[] north,
                             final double[] east) {
        var maxDistance = 0.0;
        for (var i = 0; i < samples.size(); i++) {
            final var data = geodesic.inverse(mean, samples.get(i));
            final var distance = data.getDistanceMeters();
            final var azimuth = data.getInitialAzimuth();
            north[i] = distance * Math.cos(azimuth);
            east[i] = distance * Math.sin(azimuth);
            maxDistance = Math.max(maxDistance, distance);
        }
        return maxDistance;
    }

    /**
     * Builds the results of the methods working on the surface of the ellipsoid.
     *
     * @param samples             positions that have been averaged.
     * @param mean                mean position.
     * @param north               north offsets of the positions from the mean, in meters.
     * @param east                east offsets of the positions from the mean, in meters.
     * @param meanResultantLength mean resultant length of the n-vectors.
     * @param maxDistance         largest geodesic distance from the mean, in meters.
     * @param iterations          number of iterations.
     * @return the results.
     */
    private Result surfaceResult(final Samples samples, final NEDPosition mean, final double[] north,
                                 final double[] east, final double meanResultantLength, final double maxDistance,
                                 final int iterations) {
        final var down = samples.positions().stream()
                .mapToDouble(position -> mean.getHeight() - position.getHeight()).toArray();
        final var covariance = WeightedStatistics.covariance(north, east, down, samples.weights(), unbiasedCovariance);
        return new Result(mean, toEcef(mean), covariance, meanResultantLength, maxDistance, iterations,
                WeightedStatistics.meanFactor(samples.weights()), geodesic);
    }

    /**
     * Converts a position to ECEF coordinates.
     *
     * @param position position to be converted.
     * @return a new ECEF position.
     */
    private static ECEFPosition toEcef(final NEDPosition position) {
        final var ecefPosition = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecefPosition);
        return ecefPosition;
    }

    /**
     * Builder of {@link PositionAverager} instances. Its methods only store values, which are validated and set into
     * the built instance by {@link #build()}, so the order of the calls does not matter.
     */
    public static final class Builder {

        /**
         * Sets the positions, or null if not provided.
         */
        private Consumer<PositionAverager> positions;

        /**
         * Sets the ECEF positions, or null if not provided.
         */
        private Consumer<PositionAverager> ecefPositions;

        /**
         * Sets the weights, or null if not provided.
         */
        private Consumer<PositionAverager> weights;

        /**
         * Sets the method, or null if not provided.
         */
        private Consumer<PositionAverager> method;

        /**
         * Sets the geodesic, or null if not provided.
         */
        private Consumer<PositionAverager> geodesic;

        /**
         * Sets the tolerance, or null if not provided.
         */
        private Consumer<PositionAverager> tolerance;

        /**
         * Sets the maximum number of iterations, or null if not provided.
         */
        private Consumer<PositionAverager> maxIterations;

        /**
         * Sets the covariance normalization, or null if not provided.
         */
        private Consumer<PositionAverager> unbiasedCovariance;

        /**
         * Constructor.
         */
        private Builder() {
        }

        /**
         * Sets the positions to be averaged. It replaces any positions previously provided to this builder.
         *
         * @param positions positions to be averaged.
         * @return this builder.
         * @see PositionAverager#setPositions(List)
         */
        public Builder positions(final List<NEDPosition> positions) {
            this.positions = averager -> averager.setPositions(positions);
            ecefPositions = null;
            return this;
        }

        /**
         * Sets the positions to be averaged from ECEF coordinates. It replaces any positions previously provided to
         * this builder.
         *
         * @param positions ECEF positions to be averaged.
         * @return this builder.
         * @see PositionAverager#setEcefPositions(List)
         */
        public Builder ecefPositions(final List<ECEFPosition> positions) {
            ecefPositions = averager -> averager.setEcefPositions(positions);
            this.positions = null;
            return this;
        }

        /**
         * Sets the weights of the positions.
         *
         * @param weights weights of the positions, or null to use unit weights.
         * @return this builder.
         * @see PositionAverager#setWeights(double[])
         */
        public Builder weights(final double[] weights) {
            this.weights = averager -> averager.setWeights(weights);
            return this;
        }

        /**
         * Sets the averaging method.
         *
         * @param method averaging method.
         * @return this builder.
         * @see PositionAverager#setMethod(PositionAveragingMethod)
         */
        public Builder method(final PositionAveragingMethod method) {
            this.method = averager -> averager.setMethod(method);
            return this;
        }

        /**
         * Sets the ellipsoid used to solve geodesic problems.
         *
         * @param geodesic ellipsoid used to solve geodesic problems.
         * @return this builder.
         * @see PositionAverager#setGeodesic(Geodesic)
         */
        public Builder geodesic(final Geodesic geodesic) {
            this.geodesic = averager -> averager.setGeodesic(geodesic);
            return this;
        }

        /**
         * Sets the tolerance of the geodesic method.
         *
         * @param tolerance tolerance expressed in meters (m).
         * @return this builder.
         * @see PositionAverager#setTolerance(double)
         */
        public Builder tolerance(final double tolerance) {
            this.tolerance = averager -> averager.setTolerance(tolerance);
            return this;
        }

        /**
         * Sets the maximum number of iterations of the geodesic method.
         *
         * @param maxIterations maximum number of iterations.
         * @return this builder.
         * @see PositionAverager#setMaxIterations(int)
         */
        public Builder maxIterations(final int maxIterations) {
            this.maxIterations = averager -> averager.setMaxIterations(maxIterations);
            return this;
        }

        /**
         * Sets whether covariances use the unbiased normalization.
         *
         * @param unbiasedCovariance true for the unbiased normalization, false for the population one.
         * @return this builder.
         * @see PositionAverager#setUnbiasedCovariance(boolean)
         */
        public Builder unbiasedCovariance(final boolean unbiasedCovariance) {
            this.unbiasedCovariance = averager -> averager.setUnbiasedCovariance(unbiasedCovariance);
            return this;
        }

        /**
         * Creates a new position averager and sets the provided values into it. Values which have not been provided
         * keep their default ones. This method can be called more than once, and each call returns a new instance.
         *
         * @return a new position averager.
         * @throws IllegalArgumentException if any of the provided values is invalid.
         */
        public PositionAverager build() {
            final var averager = new PositionAverager();
            Stream.of(positions, ecefPositions, weights, method, geodesic, tolerance, maxIterations,
                            unbiasedCovariance)
                    .filter(Objects::nonNull)
                    .forEach(setting -> setting.accept(averager));
            return averager;
        }
    }

    /**
     * Positions taking part in an estimation.
     *
     * @param positions positions with non-zero weight.
     * @param weights   their weights, adding up to one.
     */
    private record Samples(List<NEDPosition> positions, double[] weights) {
    }

    /**
     * Results of an estimation.
     *
     * @param position            average position.
     * @param ecefPosition        average position in ECEF coordinates.
     * @param covariance          covariance in NED axes at the average position.
     * @param meanResultantLength mean resultant length of the n-vectors.
     * @param maxDistance         largest geodesic distance from the average position, in meters.
     * @param iterations          number of iterations.
     * @param meanFactor          factor turning the covariance into the one of the mean.
     * @param geodesic            ellipsoid used in the estimation.
     */
    private record Result(NEDPosition position, ECEFPosition ecefPosition, Matrix covariance,
                          double meanResultantLength, double maxDistance, int iterations, double meanFactor,
                          Geodesic geodesic) {
    }
}
