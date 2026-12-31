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
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionCovarianceConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;

import java.util.ArrayList;
import java.util.Iterator;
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
 * <b>Accuracy of the results.</b> Results are those of the selected method, computed from all the positions: the mean
 * of {@code ECEF} and {@code N_VECTOR} is obtained in closed form and is exact, within rounding error, and that of
 * {@code GEODESIC} is iterative, stopping when the weighted mean of the horizontal residuals is shorter than
 * {@link #getTolerance()}. There is one limit: latitude, longitude and height are obtained from ECEF coordinates with
 * {@link ECEFtoNEDPositionConverter}, which close to the polar axis, but not on it (within about 1 m of it), can have a
 * horizontal position error of about 15 cm near the surface of the Earth, and more at larger heights. It applies to the
 * positions given with {@link #setEcefPositions(List)}, with any method, and to the mean position of the {@code ECEF}
 * method when there is more than one position of non-zero weight, and therefore to what is computed from them, such as
 * {@link #getAveragePosition()}, {@link #getMaxDistance()} and {@link #getCurvilinearCovariance()}. The mean of the
 * {@code ECEF} method as returned by {@link #getAverageEcefPosition()} is not converted, so the limit does not apply to
 * it unless the positions were given in ECEF coordinates.
 *
 * <p>
 * Positions with zero weight do not affect any result. When only one position has a non-zero weight, the mean is an
 * exact copy of it, the covariances are zero and no iterations are needed.
 *
 * <p>
 * <b>Inputs.</b> Positions are given either as a list, which is copied ({@link #setPositions(List)},
 * {@link #setEcefPositions(List)}), or as a source that can be read again, such as a database query
 * ({@link #setPositionSource(Iterable)}, {@link #setWeightedPositionSource(Iterable)}). Both inputs are processed by
 * the same code, so for the same positions and weights in the same order their results are bit-identical. The
 * estimation reads the input several times, or passes, keeping only a fixed set of numbers, so it needs constant memory
 * besides the input itself. {@link #getPasses()} reports the number of passes made:
 *
 * <table>
 *     <caption>Passes over the positions</caption>
 *     <tr><th>Case</th><th>Passes</th><th>What each pass computes</th></tr>
 *     <tr>
 *         <td>A single position of non-zero weight, any method</td>
 *         <td>1</td>
 *         <td>The position itself</td>
 *     </tr>
 *     <tr>
 *         <td>{@code ECEF}</td>
 *         <td>2</td>
 *         <td>Mean and covariance; then the maximum distance from the mean</td>
 *     </tr>
 *     <tr>
 *         <td>{@code N_VECTOR}</td>
 *         <td>2</td>
 *         <td>Mean; then the covariance and maximum distance from the mean</td>
 *     </tr>
 *     <tr>
 *         <td>{@code GEODESIC}</td>
 *         <td>{@code getIterations() + 1}</td>
 *         <td>The n-vector mean; then one iteration per pass, the last of which gives the covariance and maximum
 *         distance</td>
 *     </tr>
 * </table>
 *
 * <p>
 * A source is never copied, and it must return a new iteration with the same positions and weights, in the same order,
 * every time it is asked. It may return the same {@link NEDPosition} or {@link WeightedPosition} instance on every
 * element, changing its contents, because no reference to them is kept. A pass whose number of positions of non-zero
 * weight or sum of weights differs from those of the first one makes the estimation fail. Other changes of the
 * positions between passes are not detected.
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
     * Cosine of latitude below which a position is considered to be at a pole.
     */
    private static final double MIN_COS_LATITUDE = 1e-12;

    /**
     * Number of components of a position.
     */
    private static final int COMPONENTS = 3;

    /**
     * Message of the exception raised for a negative or non-finite weight.
     */
    private static final String INVALID_WEIGHT_MESSAGE = "weights must be finite and non-negative";

    /**
     * Message of the exception raised for a null position.
     */
    private static final String NULL_POSITION_MESSAGE = "positions cannot contain null elements";

    /**
     * Copies of the positions to be averaged, or null if not set.
     */
    private List<NEDPosition> positions;

    /**
     * Weights of the positions, or null to use unit weights.
     */
    private double[] weights;

    /**
     * Source of positions that can be read again, or null if not set.
     */
    private Iterable<WeightedPosition> source;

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
     * @return copies of the positions to be averaged, or null if not set or if a source is used.
     */
    public List<NEDPosition> getPositions() {
        return positions != null ? positions.stream().map(NEDPosition::new).toList() : null;
    }

    /**
     * Sets the positions to be averaged. Latitudes and longitudes are expressed in radians and heights in meters.
     * Positions are copied. It replaces any position or source previously set.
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
            checkPosition(position);
            copies.add(new NEDPosition(position));
        }

        if (weights != null && weights.length != copies.size()) {
            throw new IllegalArgumentException("number of positions must match the number of weights");
        }
        this.positions = copies;
        source = null;
    }

    /**
     * Sets the positions to be averaged from ECEF coordinates expressed in meters, which are converted using the WGS84
     * ellipsoid. It replaces any position or source previously set. The conversion is approximate close to the polar
     * axis, as described in this class.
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
     * Sets a source of positions that can be read again, all with unit weight. Latitudes and longitudes are expressed
     * in radians and heights in meters. It replaces any position, source and weight previously set.
     *
     * <p>
     * The source is kept, not copied, and it is read by {@link #estimate()}, which validates its positions. It must
     * return the same positions in the same order on every iteration, as described in the documentation of this class,
     * and it may reuse one instance.
     *
     * @param source source of the positions to be averaged.
     * @throws IllegalArgumentException if the source is null.
     */
    public void setPositionSource(final Iterable<NEDPosition> source) {
        checkSource(source);
        replaceBySource(() -> unitWeighted(source.iterator()));
    }

    /**
     * Sets a source of weighted positions that can be read again. Latitudes and longitudes are expressed in radians
     * and heights in meters. Only the ratios of the weights matter, and positions of zero weight do not affect any
     * result. It replaces any position, source and weight previously set.
     *
     * <p>
     * The source is kept, not copied, and it is read by {@link #estimate()}, which validates its elements. It must
     * return the same positions and weights in the same order on every iteration, as described in the documentation of
     * this class, and it may reuse instances of {@link NEDPosition}.
     *
     * @param source source of the weighted positions to be averaged.
     * @throws IllegalArgumentException if the source is null.
     */
    public void setWeightedPositionSource(final Iterable<WeightedPosition> source) {
        checkSource(source);
        replaceBySource(source);
    }

    /**
     * Gets the weights of the positions.
     *
     * @return a copy of the weights, or null if unit weights are used or if a source is used.
     */
    public double[] getWeights() {
        return weights != null ? weights.clone() : null;
    }

    /**
     * Sets the weights of the positions. Only their ratios matter. Weights are copied.
     *
     * @param weights weights of the positions, or null to use unit weights.
     * @throws IllegalArgumentException if a weight is negative or not finite, the sum of weights is not positive and
     *                                  finite, positions are set and their number differs from the length of the
     *                                  weights, or a source is set and the weights are not null.
     */
    public void setWeights(final double[] weights) {
        if (weights == null) {
            this.weights = null;
            return;
        }
        if (source != null) {
            throw new IllegalArgumentException("weights of a source are given by its weighted positions");
        }

        var sum = 0.0;
        for (final var weight : weights) {
            if (!Double.isFinite(weight) || weight < 0.0) {
                throw new IllegalArgumentException(INVALID_WEIGHT_MESSAGE);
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
     * Indicates whether an estimation can be computed, which requires positions or a source to be set. The contents of
     * a source are only checked by {@link #estimate()}.
     *
     * @return true if positions or a source have been set, false otherwise.
     */
    public boolean isReady() {
        return positions != null || source != null;
    }

    /**
     * Computes the average position and its covariance with the current settings. Previous results are discarded, so a
     * failure leaves no results. The accuracy of the results is described in this class.
     *
     * @throws NotReadyException          if neither positions nor a source have been set.
     * @throws IllegalArgumentException   if a source returns a null element, a position with a coordinate that is not
     *                                    finite or a latitude outside [-PI/2, PI/2], a weight that is negative or not
     *                                    finite, or weights whose sum is not finite.
     * @throws PositionAveragingException if the mean is undefined (the centroid of the {@code ECEF} method is within
     *                                    43 km of the center of the Earth or cannot be converted to finite coordinates,
     *                                    or the mean resultant length of the n-vectors of the other methods vanishes),
     *                                    if the {@code GEODESIC} method does not converge within the maximum number of
     *                                    iterations, or if a source has no position of non-zero weight or does not
     *                                    return the same number of positions and sum of weights on every pass.
     */
    public void estimate() throws NotReadyException, PositionAveragingException {
        if (!isReady()) {
            throw new NotReadyException("positions have not been set");
        }
        result = null;

        final var samples = source != null ? source : listSamples();

        // first pass, common to every method
        final var accumulator = new PositionAccumulator();
        accumulator.setUnbiasedCovariance(unbiasedCovariance);
        NEDPosition first = null;
        for (final var sample : samples) {
            checkSample(sample);
            accumulator.add(sample.position(), sample.weight());
            if (first == null && sample.weight() > 0.0) {
                first = new NEDPosition(sample.position());
            }
        }
        if (accumulator.isEmpty()) {
            throw new PositionAveragingException("there are no positions with non-zero weight");
        }
        if (accumulator.getCount() == 1) {
            result = estimateSingle(first);
            return;
        }

        result = switch (method) {
            case ECEF -> estimateEcef(samples, accumulator);
            case N_VECTOR -> estimateNVector(samples, accumulator);
            case GEODESIC -> estimateGeodesic(samples, accumulator);
        };
    }

    /**
     * Gets the average position, with latitude and longitude expressed in radians and height in meters. It is exact,
     * within rounding error, for the {@code ECEF} and {@code N_VECTOR} methods, and iterative to the tolerance for the
     * {@code GEODESIC} one. That of the {@code ECEF} method is subject to the limit near the polar axis described in
     * this class.
     *
     * @return a new instance containing the average position, or null if not available.
     */
    public NEDPosition getAveragePosition() {
        return result != null ? new NEDPosition(result.position()) : null;
    }

    /**
     * Gets the average position, with the accuracy described in {@link #getAveragePosition()}. Latitude and longitude
     * are expressed in radians and height in meters.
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
     * Gets the average position expressed in ECEF coordinates, in meters. It is exact, within rounding error, for the
     * {@code ECEF} and {@code N_VECTOR} methods, and iterative to the tolerance for the {@code GEODESIC} one. For
     * positions given in ECEF coordinates, see the limit near the polar axis described in this class.
     *
     * @return a new instance containing the average position, or null if not available.
     */
    public ECEFPosition getAverageEcefPosition() {
        return result != null ? new ECEFPosition(result.ecefPosition()) : null;
    }

    /**
     * Gets the average position expressed in ECEF coordinates, in meters, with the accuracy described in
     * {@link #getAverageEcefPosition()}.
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
     * positions and close to 0 when the mean is ill-defined. It is exact, within rounding error.
     *
     * @return the mean resultant length, or NaN if not available.
     */
    public double getMeanResultantLength() {
        return result != null ? result.meanResultantLength() : Double.NaN;
    }

    /**
     * Gets the number of iterations of the last estimation. This count is exact.
     *
     * @return the number of iterations, which is 0 if not available, for methods other than
     * {@link PositionAveragingMethod#GEODESIC} and when there is only one effective position.
     */
    public int getIterations() {
        return result != null ? result.iterations() : 0;
    }

    /**
     * Gets the number of times the positions, or their source, were read by the last estimation, as described in the
     * documentation of this class. This count is exact.
     *
     * @return the number of passes, which is 0 if not available.
     */
    public int getPasses() {
        return result != null ? result.passes() : 0;
    }

    /**
     * Gets the largest geodesic distance, on the surface of the ellipsoid, from the average position to any position
     * with non-zero weight. It is exact, within rounding error, for the reported average position, and therefore has
     * the accuracy of that position.
     *
     * @return the distance expressed in meters (m), or NaN if not available.
     */
    public double getMaxDistance() {
        return result != null ? result.maxDistance() : Double.NaN;
    }

    /**
     * Gets the largest geodesic distance, on the surface of the ellipsoid, from the average position to any position
     * with non-zero weight, with the accuracy described in {@link #getMaxDistance()}.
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
     * centered ECEF residuals rotated into the NED axes. It is exact, within rounding error, for the {@code ECEF}
     * method; for the other methods it is taken about the reported mean, whose accuracy is described in this class.
     *
     * @return a new 3x3 matrix, or null if not available.
     */
    public Matrix getCovariance() {
        return result != null ? new Matrix(result.covariance()) : null;
    }

    /**
     * Gets the covariance of the positions, with the meaning and accuracy described in {@link #getCovariance()}.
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
     * {@link #getCovariance()} rotated from the NED axes at the average position, with the same accuracy.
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
     * it is only valid for independent positions. It is as accurate as {@link #getCovariance()}.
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
     * estimation was computed. It is a first order (linearized) conversion of {@link #getCovariance()} at the average
     * position, so it is approximate for positions spread widely or close to a pole.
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
     * when all positions have the same height, or there are too few of them) gives a smallest accuracy of 0. It is
     * derived from that covariance, and has its accuracy.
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
     * {@link #getCovariance()}. A singular covariance gives a smallest accuracy of 0. It is derived from that
     * covariance, and has its accuracy.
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
     * Its confidence regions answer the question "is this position consistent with the cloud of positions?". Position
     * and covariance have the accuracy of {@link #getAveragePosition()} and {@link #getCovariance()}.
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
     * with the estimated average?". Position and covariance have the accuracy of {@link #getAveragePosition()} and
     * {@link #getAverageCovariance()}.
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
     * Checks that a source is provided.
     *
     * @param source source to be checked.
     * @throws IllegalArgumentException if it is null.
     */
    private static void checkSource(final Iterable<?> source) {
        if (source == null) {
            throw new IllegalArgumentException("source cannot be null");
        }
    }

    /**
     * Checks that a position is valid.
     *
     * @param position position to be checked.
     * @throws IllegalArgumentException if it is null, a coordinate is not finite or its latitude is outside
     *                                  [-PI/2, PI/2].
     */
    private static void checkPosition(final NEDPosition position) {
        if (position == null) {
            throw new IllegalArgumentException(NULL_POSITION_MESSAGE);
        }
        if (!isFinite(position)) {
            throw new IllegalArgumentException("positions must have finite coordinates");
        }
        if (Math.abs(position.getLatitude()) > Math.PI / 2.0) {
            throw new IllegalArgumentException("latitude of positions must be within [-PI/2, PI/2]");
        }
    }

    /**
     * Checks that an element of an input is valid.
     *
     * @param sample element to be checked.
     * @throws IllegalArgumentException if it is null, its position is not valid, or its weight is negative or not
     *                                  finite.
     */
    private static void checkSample(final WeightedPosition sample) {
        if (sample == null) {
            throw new IllegalArgumentException(NULL_POSITION_MESSAGE);
        }
        checkPosition(sample.position());
        if (!Double.isFinite(sample.weight()) || sample.weight() < 0.0) {
            throw new IllegalArgumentException(INVALID_WEIGHT_MESSAGE);
        }
    }

    /**
     * Gives unit weight to the positions of an iteration.
     *
     * @param positions iteration of positions.
     * @return the iteration of weighted positions.
     */
    private static Iterator<WeightedPosition> unitWeighted(final Iterator<NEDPosition> positions) {
        return new Iterator<>() {
            @Override
            public boolean hasNext() {
                return positions.hasNext();
            }

            @Override
            public WeightedPosition next() {
                return new WeightedPosition(positions.next(), 1.0);
            }
        };
    }

    /**
     * Sets a source, removing positions and weights.
     *
     * @param source source of weighted positions.
     */
    private void replaceBySource(final Iterable<WeightedPosition> source) {
        this.source = source;
        positions = null;
        weights = null;
    }

    /**
     * Presents the list of positions and its weights as a source, so that both inputs are processed by the same code.
     *
     * @return a source backed by the list.
     */
    private Iterable<WeightedPosition> listSamples() {
        final var list = positions;
        final var listWeights = weights;
        return () -> new Iterator<>() {
            private int index;

            @Override
            public boolean hasNext() {
                return index < list.size();
            }

            @Override
            public WeightedPosition next() {
                final var sample = new WeightedPosition(list.get(index),
                        listWeights != null ? listWeights[index] : 1.0);
                index++;
                return sample;
            }
        };
    }

    /**
     * Computes the results when there is only one effective position.
     *
     * @param position copy of the only position.
     * @return the results.
     */
    private Result estimateSingle(final NEDPosition position) {
        return new Result(position, toEcef(position), Matrix.diagonal(new double[COMPONENTS]), 1.0, 0.0, 0, 1,
                1.0, geodesic);
    }

    /**
     * Computes the results with the Euclidean mean in ECEF coordinates.
     *
     * @param samples     positions to be averaged.
     * @param accumulator accumulation of the first pass.
     * @return the results.
     * @throws PositionAveragingException if the centroid is too close to the center of the Earth, or the input changes
     *                                    between passes.
     */
    private Result estimateEcef(final Iterable<WeightedPosition> samples, final PositionAccumulator accumulator)
            throws PositionAveragingException {
        final var mean = accumulator.getCentroidPosition();
        final var covariance = accumulator.getCentroidCovariance();
        final var residuals = residuals(mean, samples, accumulator);
        return new Result(mean, accumulator.getCentroid(), covariance, accumulator.getMeanResultantLength(),
                residuals.maxDistance, 0, 2, accumulator.meanFactor(), geodesic);
    }

    /**
     * Computes the results with the mean of n-vectors (Gade 2010, equation (17)).
     *
     * @param samples     positions to be averaged.
     * @param accumulator accumulation of the first pass.
     * @return the results.
     * @throws PositionAveragingException if the mean is undefined, or the input changes between passes.
     */
    private Result estimateNVector(final Iterable<WeightedPosition> samples, final PositionAccumulator accumulator)
            throws PositionAveragingException {
        final var mean = accumulator.getNVectorAveragePosition();
        final var residuals = residuals(mean, samples, accumulator);
        return surfaceResult(mean, residuals, accumulator, 0, 2);
    }

    /**
     * Computes the results with the geodesic mean, using Algorithm A1 of Buss and Fillmore.
     *
     * @param samples     positions to be averaged.
     * @param accumulator accumulation of the first pass.
     * @return the results.
     * @throws PositionAveragingException if the mean is undefined, iterations do not converge, or the input changes
     *                                    between passes.
     */
    private Result estimateGeodesic(final Iterable<WeightedPosition> samples, final PositionAccumulator accumulator)
            throws PositionAveragingException {
        final var mean = accumulator.getNVectorAveragePosition();
        for (var i = 1; i <= maxIterations; i++) {
            final var residuals = residuals(mean, samples, accumulator);
            final var step = Math.hypot(residuals.meanNorth, residuals.meanEast);
            if (step < tolerance) {
                return surfaceResult(mean, residuals, accumulator, i, i + 1);
            }

            final var destination = geodesic.destination(mean.getLatitude(), mean.getLongitude(),
                    Math.atan2(residuals.meanEast, residuals.meanNorth), step);
            mean.setLatitude(destination.getEndLatitude());
            mean.setLongitude(destination.getEndLongitude());
        }
        throw new PositionAveragingException("geodesic mean did not converge");
    }

    /**
     * Reads the positions once, accumulating their offsets from a mean position: north and east along geodesics of the
     * ellipsoid, and down from the difference of heights.
     *
     * @param mean        position where the tangent space is located.
     * @param samples     positions whose offsets are computed.
     * @param accumulator accumulation of the first pass, used to check that the input has not changed.
     * @return the accumulated offsets.
     * @throws PositionAveragingException if the number of positions of non-zero weight or their sum of weights differ
     *                                    from those of the first pass.
     */
    private Residuals residuals(final NEDPosition mean, final Iterable<WeightedPosition> samples,
                                final PositionAccumulator accumulator) throws PositionAveragingException {
        final var result = new Residuals();
        for (final var sample : samples) {
            checkSample(sample);
            if (sample.weight() > 0.0) {
                final var position = sample.position();
                final var data = geodesic.inverse(mean, position);
                final var distance = data.getDistanceMeters();
                final var azimuth = data.getInitialAzimuth();
                result.add(distance * Math.cos(azimuth), distance * Math.sin(azimuth),
                        mean.getHeight() - position.getHeight(), sample.weight());
                result.maxDistance = Math.max(result.maxDistance, distance);
            }
        }
        // weights are added in the same order as in the first pass, so sums must be identical
        if (result.count != accumulator.getCount()
                || Double.compare(result.sumOfWeights, accumulator.getSumOfWeights()) != 0) {
            throw new PositionAveragingException("positions changed between passes");
        }
        return result;
    }

    /**
     * Builds the results of the methods working on the surface of the ellipsoid. The covariance is the second moment of
     * the offsets about the mean, which are not centered again.
     *
     * @param mean        mean position.
     * @param residuals   offsets of the positions from the mean.
     * @param accumulator accumulation of the first pass.
     * @param iterations  number of iterations.
     * @param passes      number of passes.
     * @return the results.
     */
    private Result surfaceResult(final NEDPosition mean, final Residuals residuals,
                                 final PositionAccumulator accumulator, final int iterations, final int passes) {
        final var normalization = accumulator.normalization();
        final var scale = normalization > 0.0 ? accumulator.getSumOfWeights() / normalization : 0.0;
        return new Result(mean, toEcef(mean), residuals.covariance(scale), accumulator.getMeanResultantLength(),
                residuals.maxDistance, iterations, passes, accumulator.meanFactor(), geodesic);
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
         * Sets the positions or their source, or null if not provided.
         */
        private Consumer<PositionAverager> input;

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
         * Sets the positions to be averaged. It replaces any positions or source previously provided to this builder.
         *
         * @param positions positions to be averaged.
         * @return this builder.
         * @see PositionAverager#setPositions(List)
         */
        public Builder positions(final List<NEDPosition> positions) {
            input = averager -> averager.setPositions(positions);
            return this;
        }

        /**
         * Sets the positions to be averaged from ECEF coordinates. It replaces any positions or source previously
         * provided to this builder.
         *
         * @param positions ECEF positions to be averaged.
         * @return this builder.
         * @see PositionAverager#setEcefPositions(List)
         */
        public Builder ecefPositions(final List<ECEFPosition> positions) {
            input = averager -> averager.setEcefPositions(positions);
            return this;
        }

        /**
         * Sets a source of positions that can be read again. It replaces any positions or source previously provided
         * to this builder. Weights cannot be provided together with a source.
         *
         * @param source source of the positions to be averaged.
         * @return this builder.
         * @see PositionAverager#setPositionSource(Iterable)
         */
        public Builder positionSource(final Iterable<NEDPosition> source) {
            input = averager -> averager.setPositionSource(source);
            return this;
        }

        /**
         * Sets a source of weighted positions that can be read again. It replaces any positions or source previously
         * provided to this builder. Weights cannot be provided together with a source.
         *
         * @param source source of the weighted positions to be averaged.
         * @return this builder.
         * @see PositionAverager#setWeightedPositionSource(Iterable)
         */
        public Builder weightedPositionSource(final Iterable<WeightedPosition> source) {
            input = averager -> averager.setWeightedPositionSource(source);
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
            Stream.of(input, weights, method, geodesic, tolerance, maxIterations, unbiasedCovariance)
                    .filter(Objects::nonNull)
                    .forEach(setting -> setting.accept(averager));
            return averager;
        }
    }

    /**
     * Running weighted moments of the offsets of positions from a mean position, updated as in West (1979).
     */
    private static final class Residuals {

        /**
         * Number of positions.
         */
        private long count;

        /**
         * Sum of weights.
         */
        private double sumOfWeights;

        /**
         * Weighted mean of the north offsets, in meters.
         */
        private double meanNorth;

        /**
         * Weighted mean of the east offsets, in meters.
         */
        private double meanEast;

        /**
         * Weighted mean of the squared north offsets.
         */
        private double northNorth;

        /**
         * Weighted mean of the products of north and east offsets.
         */
        private double northEast;

        /**
         * Weighted mean of the products of north and down offsets.
         */
        private double northDown;

        /**
         * Weighted mean of the squared east offsets.
         */
        private double eastEast;

        /**
         * Weighted mean of the products of east and down offsets.
         */
        private double eastDown;

        /**
         * Weighted mean of the squared down offsets.
         */
        private double downDown;

        /**
         * Largest geodesic distance from the mean position, in meters.
         */
        private double maxDistance;

        /**
         * Adds the offsets of a position.
         *
         * @param north  north offset, in meters.
         * @param east   east offset, in meters.
         * @param down   down offset, in meters.
         * @param weight positive weight of the position.
         */
        private void add(final double north, final double east, final double down, final double weight) {
            count++;
            sumOfWeights += weight;
            final var beta = weight / sumOfWeights;
            meanNorth += beta * (north - meanNorth);
            meanEast += beta * (east - meanEast);
            northNorth += beta * (north * north - northNorth);
            northEast += beta * (north * east - northEast);
            northDown += beta * (north * down - northDown);
            eastEast += beta * (east * east - eastEast);
            eastDown += beta * (east * down - eastDown);
            downDown += beta * (down * down - downDown);
        }

        /**
         * Gets the second moment of the offsets multiplied by a factor.
         *
         * @param scale factor turning the population normalization into the requested one.
         * @return a new exactly symmetric 3x3 matrix.
         */
        private Matrix covariance(final double scale) {
            final var result = Matrix.diagonal(
                    new double[]{scale * northNorth, scale * eastEast, scale * downDown});
            result.setElementAt(0, 1, scale * northEast);
            result.setElementAt(1, 0, scale * northEast);
            result.setElementAt(0, 2, scale * northDown);
            result.setElementAt(2, 0, scale * northDown);
            result.setElementAt(1, 2, scale * eastDown);
            result.setElementAt(2, 1, scale * eastDown);
            return result;
        }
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
     * @param passes              number of passes over the positions.
     * @param meanFactor          factor turning the covariance into the one of the mean.
     * @param geodesic            ellipsoid used in the estimation.
     */
    private record Result(NEDPosition position, ECEFPosition ecefPosition, Matrix covariance,
                          double meanResultantLength, double maxDistance, int iterations, int passes,
                          double meanFactor, Geodesic geodesic) {
    }
}
