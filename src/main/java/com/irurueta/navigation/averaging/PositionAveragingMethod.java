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

/**
 * Method used to compute the average of several positions and its covariance.
 *
 * <p>
 * Positions are denoted by latitude, longitude and height, each with an optional non-negative weight. Every method
 * computes weighted means, and returns the covariance in square meters in the local NED (north, east, down) axes at the
 * mean position.
 */
public enum PositionAveragingMethod {

    /**
     * Euclidean mean in ECEF coordinates.
     *
     * <p>
     * <b>Computes:</b> the weighted centroid of the Cartesian ECEF positions, converted back to latitude, longitude and
     * height. The covariance is the one of the centered ECEF residuals, rotated into the NED axes at the mean.
     *
     * <p>
     * <b>Use it</b> for repeated measurements of a single point (for example the fixes of a static receiver), where the
     * mean lies inside the cloud of measurements, or when a covariance in ECEF axes is wanted. It is a closed form.
     *
     * <p>
     * <b>Limits:</b> the centroid of points on a curved surface is below the surface, so the height is biased by
     * approximately {@code -(sigmaN^2 + sigmaE^2) / (2 R)}, where {@code sigmaN} and {@code sigmaE} are the north and
     * east standard deviations of the positions and {@code R} is the radius of the Earth. The bias is negligible for
     * clustered positions and grows with the square of their spread. There is no singularity at the poles or at the
     * &plusmn;180&deg; meridian, but the mean is undefined when the centroid falls close to the center of the Earth, as
     * it happens with antipodal positions. Conversions to and from ECEF coordinates use the WGS84 ellipsoid.
     *
     * <p>
     * <b>Source:</b> Euclidean sample mean and covariance, with the frame conversions of P. D. Groves, <i>Principles of
     * GNSS, Inertial, and Multisensor Integrated Navigation Systems</i>, 2nd ed., 2013.
     */
    ECEF,

    /**
     * Mean of the n-vectors, the unit normals to the ellipsoid at each position.
     *
     * <p>
     * <b>Computes:</b> the direction of the weighted sum of the n-vectors, which gives latitude and longitude of the
     * mean. The height is the weighted mean of the heights. On the ellipsoid this averages the normals.
     *
     * <p>
     * <b>Use it</b> when the cost matters, since it is a closed form, or when the positions are spread over more than a
     * hemisphere.
     *
     * <p>
     * <b>Limits:</b> it is a "center of gravity" definition of the mean, not the point that minimizes the distances on
     * the surface, so it differs from {@link #GEODESIC} by an amount that grows with the spread of the positions. There
     * is no singularity at the poles or at the &plusmn;180&deg; meridian, but the mean is undefined when the mean
     * resultant length of the n-vectors vanishes, for example with two antipodal positions or with positions spread
     * evenly around the Earth.
     *
     * <p>
     * <b>Source:</b> K. Gade, "A Non-singular Horizontal Position Representation", <i>The Journal of Navigation</i>,
     * vol. 63, no. 3, pp. 395-417, 2010, section 5.3.6, equation (17), where it is stated for a spherical Earth. For
     * the mean resultant length see K. V. Mardia and P. E. Jupp, <i>Directional Statistics</i>, Wiley, 2000.
     */
    N_VECTOR,

    /**
     * Geodesic (Fr&eacute;chet or Karcher) mean on the ellipsoid.
     *
     * <p>
     * <b>Computes:</b> iteratively, the point of the ellipsoid that minimizes the weighted sum of squared geodesic
     * distances to the positions, starting at the {@link #N_VECTOR} mean. The height is the weighted mean of the
     * heights. The covariance is the one of the residuals in the tangent space at the mean.
     *
     * <p>
     * <b>Use it</b> by default: it has a least squares definition on the surface, it has no height bias and no
     * singularity at the poles or at the &plusmn;180&deg; meridian, and it needs few iterations for clustered
     * positions.
     *
     * <p>
     * <b>Limits:</b> it is iterative, so it is more expensive than the closed forms and it might not converge. On a
     * sphere, the mean is unique when all positions with non-zero weight lie in a closed hemisphere and at least one of
     * them is interior to it (Buss and Fillmore 2001, Theorem 1), which on the ellipsoid is an approximation. A largest
     * distance from the mean below a quarter of a great circle shows that the positions lie in the hemisphere centered
     * at the mean (Pennec 2006, section 4.6). Without that condition the iteration can converge to a local minimum. It
     * is undefined in the same cases as {@link #N_VECTOR}.
     *
     * <p>
     * <b>Sources:</b>
     * <ul>
     *     <li>
     *         M. Fr&eacute;chet, "Les &eacute;l&eacute;ments al&eacute;atoires de nature quelconque dans un espace
     *         distanci&eacute;", <i>Annales de l'Institut Henri Poincar&eacute;</i>, vol. 10, no. 4, pp. 215-310, 1948.
     *     </li>
     *     <li>
     *         H. Karcher, "Riemannian center of mass and mollifier smoothing", <i>Communications on Pure and Applied
     *         Mathematics</i>, vol. 30, no. 5, pp. 509-541, 1977.
     *     </li>
     *     <li>
     *         S. R. Buss and J. P. Fillmore, "Spherical averages and applications to spherical splines and
     *         interpolation", <i>ACM Transactions on Graphics</i>, vol. 20, no. 2, pp. 95-126, 2001, section 3,
     *         Algorithm A1 (tangent plane average, with linear convergence) and Theorem 1 (uniqueness of the mean).
     *     </li>
     *     <li>
     *         X. Pennec, "Intrinsic Statistics on Riemannian Manifolds: Basic Tools for Geometric Measurements",
     *         <i>Journal of Mathematical Imaging and Vision</i>, vol. 25, no. 1, pp. 127-154, 2006, section 4.6
     *         (Gauss-Newton iteration and distance check) and Definition 6 in section 5 (covariance in the tangent
     *         space).
     *     </li>
     *     <li>
     *         B. Afsari, "Riemannian L^p center of mass: existence, uniqueness, and convexity", <i>Proceedings of the
     *         American Mathematical Society</i>, vol. 139, no. 2, pp. 655-673, 2011.
     *     </li>
     *     <li>
     *         C. F. F. Karney, "Algorithms for geodesics", <i>Journal of Geodesy</i>, vol. 87, pp. 43-55, 2013, for the
     *         geodesic problems on the ellipsoid.
     *     </li>
     * </ul>
     */
    GEODESIC
}
