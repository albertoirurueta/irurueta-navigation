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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.navigation.Accuracy2D;
import com.irurueta.navigation.Accuracy3D;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.FrameType;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionCovarianceConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionCovarianceConverter;
import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.units.Angle;
import com.irurueta.units.AngleConverter;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;

import java.util.Arrays;
import java.util.List;
import java.util.stream.IntStream;

/**
 * A position together with the covariance of its error, or of a cloud of positions around it.
 *
 * <p>
 * The position can be given as a {@link NEDPosition}, and then the covariance is resolved in the local NED (north,
 * east, down) axes at that position, or as an {@link ECEFPosition}, and then it is resolved in ECEF (x, y, z) axes.
 * Both representations of the position and of the covariance are always available, and {@link #toNed()} and
 * {@link #toEcef()} change the frame of the axes. The frame only changes how the residual of a tested position from
 * this one is computed. Lengths, directions and standard deviations do not depend on it.
 *
 * <p>
 * Covariances are 3x3 matrices expressed in square meters (m&sup2;), positions use the WGS84 ellipsoid, and regions
 * assume a Gaussian distribution: the region having a confidence {@code p} in {@code n} dimensions is scaled by
 * {@code k = sqrt(chi2inv(p, n))} standard deviations, with {@code n = 3} for the ellipsoid and {@code n = 2} for the
 * horizontal ellipse.
 *
 * <p>
 * A position can be tested against the region of a confidence around this one, in 3 dimensions with
 * {@link #contains(NEDPosition, double)} or in the horizontal plane with
 * {@link #containsHorizontally(NEDPosition, double)}. The test uses the squared Mahalanobis distance
 * {@code d' S^-1 d} of the residual {@code d} of the tested position from this one, which approximately follows a
 * chi-square distribution having as many degrees of freedom as dimensions (Pennec, X., "Intrinsic Statistics on
 * Riemannian Manifolds: Basic Tools for Geometric Measurements," Journal of Mathematical Imaging and Vision, vol. 25,
 * no. 1, pp. 127-154, 2006, Definition 7 and Theorem 7).
 *
 * <p>
 * The covariance given to this class decides which question the test answers. With the covariance of a cloud of
 * positions (or of the error of a single measurement) it answers "is this position consistent with the cloud?". With
 * the covariance of the estimated average it answers "is this position consistent with the estimated average?".
 *
 * <p>
 * A singular covariance is accepted. Directions whose variance is not larger than 1e-14 times the largest one have no
 * spread: a tested position is only inside a region when its residual along them is not larger than the larger of
 * 1e-6 m and 1e-7 times the largest standard deviation, and otherwise its distance is infinite. With a zero covariance
 * only this position itself is inside. The number of degrees of freedom is still the number of dimensions, so the
 * fraction of the positions of a singular distribution that are inside a region is larger than its confidence.
 *
 * <p>
 * Positions, both the one given to this class and the tested ones, must have finite coordinates and a finite distance
 * to the center of the Earth of at least 43 km. Coordinates above about 1e154 m are rejected, because that distance
 * overflows.
 *
 * <p>
 * Instances are immutable: everything is copied when it is given and when it is returned.
 */
public final class PositionWithCovariance {

    /**
     * Number of dimensions of a position.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Number of dimensions of the horizontal plane.
     */
    private static final int HORIZONTAL_DIMENSIONS = 2;

    /**
     * Smallest number of positions of the boundary of a region.
     */
    private static final int MIN_BOUNDARY_POSITIONS = 3;

    /**
     * Largest component of a unit vector accepted along a horizontal axis without spread. It is the square root of the
     * relative threshold below which a variance is considered to have no spread.
     */
    private static final double AZIMUTH_TOLERANCE = 1e-7;

    /**
     * Smallest residual accepted along a direction without spread (m), which is above the rounding error of ECEF
     * conversions.
     */
    private static final double MIN_RESIDUAL_TOLERANCE = 1e-6;

    /**
     * Largest residual accepted along a direction without spread, relative to the largest standard deviation. It is the
     * square root of the relative threshold below which a variance is considered to have no spread.
     */
    private static final double RELATIVE_RESIDUAL_TOLERANCE = 1e-7;

    /**
     * Message of the exception thrown when a tested position is null.
     */
    private static final String POSITION_REQUIRED = "position is required";

    /**
     * Position resolved on the NED frame.
     */
    private final NEDPosition nedPosition;

    /**
     * Position resolved on the ECEF frame.
     */
    private final ECEFPosition ecefPosition;

    /**
     * Covariance in the NED axes at the position (m&sup2;).
     */
    private final Matrix nedCovariance;

    /**
     * Covariance in ECEF axes (m&sup2;).
     */
    private final Matrix ecefCovariance;

    /**
     * Frame of the axes.
     */
    private final FrameType frameType;

    /**
     * Ellipsoid used to compute distances along its surface.
     */
    private final Geodesic geodesic;

    /**
     * Principal axes of the NED covariance.
     */
    private final PrincipalAxes axes;

    /**
     * Principal axes of the north and east block of the NED covariance.
     */
    private final PrincipalAxes horizontalAxes;

    /**
     * Creates a position whose covariance is resolved in the local NED axes, using the WGS84 geodesic.
     *
     * @param position   position resolved on the NED frame.
     * @param covariance 3x3 covariance in the NED axes at the position (m&sup2;).
     * @throws IllegalArgumentException if an argument is null, a coordinate is not finite, the latitude is not within
     *                                  [-&pi;/2, &pi;/2], the position is within 43 km of the center of the Earth, or
     *                                  the covariance is not a 3x3, finite, symmetric and positive semi-definite
     *                                  matrix.
     */
    public PositionWithCovariance(final NEDPosition position, final Matrix covariance) {
        this(position, covariance, Geodesic.WGS84);
    }

    /**
     * Creates a position whose covariance is resolved in the local NED axes.
     *
     * @param position   position resolved on the NED frame.
     * @param covariance 3x3 covariance in the NED axes at the position (m&sup2;).
     * @param geodesic   ellipsoid used to compute distances along its surface.
     * @throws IllegalArgumentException if an argument is null, a coordinate is not finite, the latitude is not within
     *                                  [-&pi;/2, &pi;/2], the position is within 43 km of the center of the Earth, or
     *                                  the covariance is not a 3x3, finite, symmetric and positive semi-definite
     *                                  matrix.
     */
    public PositionWithCovariance(final NEDPosition position, final Matrix covariance, final Geodesic geodesic) {
        checkNotNull(position, covariance, geodesic);
        checkNedCoordinates(position);

        nedPosition = new NEDPosition(position);
        nedCovariance = validatedCopy(covariance);
        ecefPosition = new ECEFPosition();
        // overwritten by the conversion
        ecefCovariance = new Matrix(nedCovariance);
        NEDtoECEFPositionCovarianceConverter.convertNEDtoECEF(nedPosition, nedCovariance, ecefPosition,
                ecefCovariance);

        frameType = FrameType.LOCAL_NAVIGATION_FRAME;
        this.geodesic = geodesic;
        axes = PrincipalAxes.of3D(nedCovariance);
        horizontalAxes = horizontalAxesOf(nedCovariance);
    }

    /**
     * Creates a position whose covariance is resolved in ECEF axes, using the WGS84 geodesic.
     *
     * @param position   position resolved on the ECEF frame.
     * @param covariance 3x3 covariance in ECEF axes (m&sup2;).
     * @throws IllegalArgumentException if an argument is null, a coordinate is not finite, the position is within 43 km
     *                                  of the center of the Earth, or the covariance is not a 3x3, finite, symmetric
     *                                  and positive semi-definite matrix.
     */
    public PositionWithCovariance(final ECEFPosition position, final Matrix covariance) {
        this(position, covariance, Geodesic.WGS84);
    }

    /**
     * Creates a position whose covariance is resolved in ECEF axes.
     *
     * @param position   position resolved on the ECEF frame.
     * @param covariance 3x3 covariance in ECEF axes (m&sup2;).
     * @param geodesic   ellipsoid used to compute distances along its surface.
     * @throws IllegalArgumentException if an argument is null, a coordinate is not finite, the position is within 43 km
     *                                  of the center of the Earth, or the covariance is not a 3x3, finite, symmetric
     *                                  and positive semi-definite matrix.
     */
    public PositionWithCovariance(final ECEFPosition position, final Matrix covariance, final Geodesic geodesic) {
        checkNotNull(position, covariance, geodesic);
        checkCoordinates(position.getX(), position.getY(), position.getZ());

        ecefPosition = new ECEFPosition(position);
        ecefCovariance = validatedCopy(covariance);
        nedPosition = new NEDPosition();
        // overwritten by the conversion
        nedCovariance = new Matrix(ecefCovariance);
        ECEFtoNEDPositionCovarianceConverter.convertECEFtoNED(ecefPosition, ecefCovariance, nedPosition,
                nedCovariance);

        frameType = FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME;
        this.geodesic = geodesic;
        axes = PrincipalAxes.of3D(nedCovariance);
        horizontalAxes = horizontalAxesOf(nedCovariance);
    }

    /**
     * Creates the same value with the axes of another frame. Nothing is validated or copied, because instances are
     * immutable.
     *
     * @param source    value to take everything but the frame from.
     * @param frameType frame of the axes.
     */
    private PositionWithCovariance(final PositionWithCovariance source, final FrameType frameType) {
        nedPosition = source.nedPosition;
        ecefPosition = source.ecefPosition;
        nedCovariance = source.nedCovariance;
        ecefCovariance = source.ecefCovariance;
        this.frameType = frameType;
        geodesic = source.geodesic;
        axes = source.axes;
        horizontalAxes = source.horizontalAxes;
    }

    /**
     * Gets the frame of the axes.
     *
     * @return {@link FrameType#LOCAL_NAVIGATION_FRAME} or {@link FrameType#EARTH_CENTERED_EARTH_FIXED_FRAME}.
     */
    public FrameType getFrameType() {
        return frameType;
    }

    /**
     * Gets the ellipsoid used to compute distances along its surface.
     *
     * @return the geodesic.
     */
    public Geodesic getGeodesic() {
        return geodesic;
    }

    /**
     * Gets the position resolved on the NED frame.
     *
     * @return a new position.
     */
    public NEDPosition getNedPosition() {
        return new NEDPosition(nedPosition);
    }

    /**
     * Gets the position resolved on the ECEF frame.
     *
     * @return a new position.
     */
    public ECEFPosition getEcefPosition() {
        return new ECEFPosition(ecefPosition);
    }

    /**
     * Gets the covariance in the axes of the frame given by {@link #getFrameType()}.
     *
     * @return a new 3x3 matrix (m&sup2;).
     */
    public Matrix getCovariance() {
        return frameType == FrameType.LOCAL_NAVIGATION_FRAME ? getNedCovariance() : getEcefCovariance();
    }

    /**
     * Gets the covariance in the NED axes at the position.
     *
     * @return a new 3x3 matrix (m&sup2;).
     */
    public Matrix getNedCovariance() {
        return new Matrix(nedCovariance);
    }

    /**
     * Gets the covariance in ECEF axes.
     *
     * @return a new 3x3 matrix (m&sup2;).
     */
    public Matrix getEcefCovariance() {
        return new Matrix(ecefCovariance);
    }

    /**
     * Gets this value with ECEF axes.
     *
     * @return this instance if it already has ECEF axes, otherwise a new one with the same position, covariance and
     * geodesic.
     */
    public PositionWithCovariance toEcef() {
        return withFrameType(FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME);
    }

    /**
     * Gets this value with the local NED axes.
     *
     * @return this instance if it already has NED axes, otherwise a new one with the same position, covariance and
     * geodesic.
     */
    public PositionWithCovariance toNed() {
        return withFrameType(FrameType.LOCAL_NAVIGATION_FRAME);
    }

    /**
     * Gets the 3D accuracy for a confidence, built from the covariance in NED axes, so the rotation of its ellipsoid is
     * expressed in those axes.
     *
     * @param confidence confidence of the 3D region, within (0, 1).
     * @return a new accuracy.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    public Accuracy3D getAccuracy3D(final double confidence) {
        checkConfidence(confidence);
        try {
            return new Accuracy3D(getNedCovariance(), confidence);
        } catch (final NonSymmetricPositiveDefiniteMatrixException e) {
            // never happens, the covariance has been validated
            throw new IllegalStateException(e);
        }
    }

    /**
     * Gets the horizontal (2D) accuracy for a confidence, built from the north and east block of the covariance.
     *
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return a new accuracy.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    public Accuracy2D getHorizontalAccuracy(final double confidence) {
        checkConfidence(confidence);
        try {
            return new Accuracy2D(horizontalBlock(nedCovariance), confidence);
        } catch (final NonSymmetricPositiveDefiniteMatrixException e) {
            // never happens, the covariance has been validated
            throw new IllegalStateException(e);
        }
    }

    /**
     * Gets the lengths of the three semi-axes of the ellipsoid of a confidence. They are the same in NED and in ECEF
     * axes.
     *
     * @param confidence confidence of the 3D region, within (0, 1).
     * @return a new array with the lengths in meters, in descending order. An axis without spread has a length of 0.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    public double[] getSemiAxesLengths(final double confidence) {
        final var factor = PrincipalAxes.factor(confidence, DIMENSIONS);
        return Arrays.stream(axes.standardDeviations()).map(deviation -> factor * deviation).toArray();
    }

    /**
     * Gets the lengths of the three semi-axes of the ellipsoid of a confidence as distances.
     *
     * @param confidence confidence of the 3D region, within (0, 1).
     * @return a new array with the lengths, in descending order.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    public Distance[] getSemiAxesLengthsAsDistances(final double confidence) {
        return Arrays.stream(getSemiAxesLengths(confidence))
                .mapToObj(PositionWithCovariance::meters)
                .toArray(Distance[]::new);
    }

    /**
     * Gets the unit directions of the semi-axes of the ellipsoid in the NED axes at the position.
     *
     * <p>
     * The sign of each direction is arbitrary, and the directions are not unique for axes of equal length. The three
     * directions can form a left-handed system.
     *
     * @return a new 3x3 matrix with one direction per column, in the order of {@link #getSemiAxesLengths(double)}. Its
     * rows are the north, east and down components.
     */
    public Matrix getNedSemiAxesDirections() {
        return axes.directions();
    }

    /**
     * Gets the unit directions of the semi-axes of the ellipsoid in ECEF axes. They are the directions of
     * {@link #getNedSemiAxesDirections()} rotated into ECEF axes.
     *
     * <p>
     * The sign of each direction is arbitrary, and the directions are not unique for axes of equal length. The three
     * directions can form a left-handed system.
     *
     * @return a new 3x3 matrix with one direction per column, in the order of {@link #getSemiAxesLengths(double)}. Its
     * rows are the x, y and z components.
     */
    public Matrix getEcefSemiAxesDirections() {
        final var rotation = CoordinateTransformation.nedToEcefMatrix(nedPosition.getLatitude(),
                nedPosition.getLongitude());
        try {
            return rotation.multiplyAndReturnNew(axes.directions());
        } catch (final WrongSizeException e) {
            // never happens
            throw new IllegalStateException(e);
        }
    }

    /**
     * Gets the length of the semi-major axis of the horizontal ellipse of a confidence.
     *
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return the length in meters.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    public double getHorizontalSemiMajorAxis(final double confidence) {
        return PrincipalAxes.factor(confidence, HORIZONTAL_DIMENSIONS) * horizontalAxes.standardDeviations()[0];
    }

    /**
     * Gets the length of the semi-major axis of the horizontal ellipse of a confidence as a distance.
     *
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return the length.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    public Distance getHorizontalSemiMajorAxisAsDistance(final double confidence) {
        return meters(getHorizontalSemiMajorAxis(confidence));
    }

    /**
     * Gets the length of the semi-minor axis of the horizontal ellipse of a confidence.
     *
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return the length in meters, 0 if the horizontal covariance is singular.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    public double getHorizontalSemiMinorAxis(final double confidence) {
        return PrincipalAxes.factor(confidence, HORIZONTAL_DIMENSIONS) * horizontalAxes.standardDeviations()[1];
    }

    /**
     * Gets the length of the semi-minor axis of the horizontal ellipse of a confidence as a distance.
     *
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return the length.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    public Distance getHorizontalSemiMinorAxisAsDistance(final double confidence) {
        return meters(getHorizontalSemiMinorAxis(confidence));
    }

    /**
     * Gets the azimuth of the major axis of the horizontal ellipse, which does not depend on the confidence. The
     * opposite azimuth describes the same axis. It is arbitrary when both horizontal semi-axes are equal.
     *
     * @return the azimuth in radians, clockwise from north, within [0, &pi;).
     */
    public double getMajorAxisAzimuth() {
        final var directions = horizontalAxes.directions();
        var azimuth = Math.atan2(directions.getElementAt(1, 0), directions.getElementAt(0, 0));
        if (azimuth < 0.0) {
            azimuth += Math.PI;
        }
        // rounding can lead to exactly pi, which is the same axis as 0
        return azimuth < Math.PI ? azimuth : 0.0;
    }

    /**
     * Gets the azimuth of the major axis of the horizontal ellipse as an angle.
     *
     * @return the azimuth, clockwise from north, within [0, &pi;) radians.
     */
    public Angle getMajorAxisAzimuthAngle() {
        return new Angle(getMajorAxisAzimuth(), AngleUnit.RADIANS);
    }

    /**
     * Gets the standard deviation (one sigma) along the north axis.
     *
     * @return the standard deviation in meters.
     */
    public double getNorthStandardDeviation() {
        return standardDeviation(nedCovariance, 0);
    }

    /**
     * Gets the standard deviation (one sigma) along the north axis as a distance.
     *
     * @return the standard deviation.
     */
    public Distance getNorthStandardDeviationAsDistance() {
        return meters(getNorthStandardDeviation());
    }

    /**
     * Gets the standard deviation (one sigma) along the east axis.
     *
     * @return the standard deviation in meters.
     */
    public double getEastStandardDeviation() {
        return standardDeviation(nedCovariance, 1);
    }

    /**
     * Gets the standard deviation (one sigma) along the east axis as a distance.
     *
     * @return the standard deviation.
     */
    public Distance getEastStandardDeviationAsDistance() {
        return meters(getEastStandardDeviation());
    }

    /**
     * Gets the standard deviation (one sigma) along the down axis.
     *
     * @return the standard deviation in meters.
     */
    public double getDownStandardDeviation() {
        return standardDeviation(nedCovariance, 2);
    }

    /**
     * Gets the standard deviation (one sigma) along the down axis as a distance.
     *
     * @return the standard deviation.
     */
    public Distance getDownStandardDeviationAsDistance() {
        return meters(getDownStandardDeviation());
    }

    /**
     * Gets the standard deviation (one sigma) along the ECEF x axis.
     *
     * @return the standard deviation in meters.
     */
    public double getXStandardDeviation() {
        return standardDeviation(ecefCovariance, 0);
    }

    /**
     * Gets the standard deviation (one sigma) along the ECEF x axis as a distance.
     *
     * @return the standard deviation.
     */
    public Distance getXStandardDeviationAsDistance() {
        return meters(getXStandardDeviation());
    }

    /**
     * Gets the standard deviation (one sigma) along the ECEF y axis.
     *
     * @return the standard deviation in meters.
     */
    public double getYStandardDeviation() {
        return standardDeviation(ecefCovariance, 1);
    }

    /**
     * Gets the standard deviation (one sigma) along the ECEF y axis as a distance.
     *
     * @return the standard deviation.
     */
    public Distance getYStandardDeviationAsDistance() {
        return meters(getYStandardDeviation());
    }

    /**
     * Gets the standard deviation (one sigma) along the ECEF z axis.
     *
     * @return the standard deviation in meters.
     */
    public double getZStandardDeviation() {
        return standardDeviation(ecefCovariance, 2);
    }

    /**
     * Gets the standard deviation (one sigma) along the ECEF z axis as a distance.
     *
     * @return the standard deviation.
     */
    public Distance getZStandardDeviationAsDistance() {
        return meters(getZStandardDeviation());
    }

    /**
     * Gets the radius of the horizontal confidence ellipse along an azimuth: the distance from this position to the
     * boundary of the 2D region of a confidence in that direction, {@code k / sqrt(u' S^-1 u)}, where
     * {@code u = (cos(azimuth), sin(azimuth))}, {@code S} is the north and east block of the covariance and {@code k}
     * is the factor for 2 dimensions. Its largest and smallest values are the semi-axes of
     * {@link #getHorizontalAccuracy(double)}.
     *
     * <p>
     * It differs from {@link #getAzimuthInterval(double, double)}: the radius describes the region that contains both
     * coordinates at once with the requested confidence, while the interval only bounds the displacement projected on
     * the azimuth, whatever the displacement across it is.
     *
     * <p>
     * The distance is measured on the surface of the ellipsoid, at zero height.
     *
     * @param azimuth    azimuth in radians, clockwise from north.
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return the radius in meters, which is 0 if there is no spread along the azimuth.
     * @throws IllegalArgumentException if azimuth is not finite, or confidence is NaN or not within (0, 1).
     */
    public double getRadius(final double azimuth, final double confidence) {
        checkAzimuth(azimuth);
        final var factor = PrincipalAxes.factor(confidence, HORIZONTAL_DIMENSIONS);
        final var direction = new double[]{Math.cos(azimuth), Math.sin(azimuth)};
        // the squared distance of a unit vector is infinite when the azimuth has no spread
        return factor / Math.sqrt(horizontalAxes.squaredDistance(direction, AZIMUTH_TOLERANCE));
    }

    /**
     * Gets the radius of the horizontal confidence ellipse along an azimuth, as a distance. See
     * {@link #getRadius(double, double)}.
     *
     * @param azimuth    azimuth, clockwise from north.
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return the radius on the surface of the ellipsoid, at zero height.
     * @throws IllegalArgumentException if azimuth is null or not finite, or confidence is NaN or not within (0, 1).
     */
    public Distance getRadius(final Angle azimuth, final double confidence) {
        return meters(getRadius(radians(azimuth), confidence));
    }

    /**
     * Gets the confidence interval of the displacement along an azimuth: half the length of the interval, centered at
     * this position, containing with a confidence the displacement projected on that azimuth,
     * {@code k sqrt(u' S u)}, where {@code u = (cos(azimuth), sin(azimuth))}, {@code S} is the north and east block of
     * the covariance and {@code k} is the factor for 1 dimension.
     *
     * <p>
     * It differs from {@link #getRadius(double, double)}, which gives the boundary of the 2D region along the azimuth.
     *
     * <p>
     * The distance is measured on the surface of the ellipsoid, at zero height.
     *
     * @param azimuth    azimuth in radians, clockwise from north.
     * @param confidence confidence of the 1D interval, within (0, 1).
     * @return the half length of the interval in meters.
     * @throws IllegalArgumentException if azimuth is not finite, or confidence is NaN or not within (0, 1).
     */
    public double getAzimuthInterval(final double azimuth, final double confidence) {
        checkAzimuth(azimuth);
        final var factor = PrincipalAxes.factor(confidence, 1);
        final var north = Math.cos(azimuth);
        final var east = Math.sin(azimuth);
        final var variance = north * north * nedCovariance.getElementAt(0, 0)
                + 2.0 * north * east * nedCovariance.getElementAt(0, 1)
                + east * east * nedCovariance.getElementAt(1, 1);
        // rounding can leave a slightly negative variance for a singular covariance
        return factor * Math.sqrt(Math.max(0.0, variance));
    }

    /**
     * Gets the confidence interval of the displacement along an azimuth, as a distance. See
     * {@link #getAzimuthInterval(double, double)}.
     *
     * @param azimuth    azimuth, clockwise from north.
     * @param confidence confidence of the 1D interval, within (0, 1).
     * @return the half length of the interval on the surface of the ellipsoid, at zero height.
     * @throws IllegalArgumentException if azimuth is null or not finite, or confidence is NaN or not within (0, 1).
     */
    public Distance getAzimuthInterval(final Angle azimuth, final double confidence) {
        return meters(getAzimuthInterval(radians(azimuth), confidence));
    }

    /**
     * Gets positions on the boundary of the horizontal region of a confidence, which can be used to draw it or to
     * compute its area or perimeter with {@link Geodesic}.
     *
     * <p>
     * Positions are sampled at equal steps of the angle of the ellipse parameter, starting at the end of the major axis
     * given by {@link #getMajorAxisAzimuth()} and going counter-clockwise, without repeating the first one. When both
     * semi-axes have spread, each one lies at {@link #getRadius(double, double)} of its azimuth from this position,
     * measured on the surface of the ellipsoid, at zero height. All of them have the height of this position. For a
     * singular horizontal covariance, they lie on the segment of the major axis, where those inside it are closer
     * than the radius, or on this position if there is no spread.
     *
     * @param confidence        confidence of the 2D region, within (0, 1).
     * @param numberOfPositions number of positions, at least 3.
     * @return an unmodifiable list of new positions.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1), or numberOfPositions is less than 3.
     */
    public List<NEDPosition> getBoundary(final double confidence, final int numberOfPositions) {
        if (numberOfPositions < MIN_BOUNDARY_POSITIONS) {
            throw new IllegalArgumentException("at least 3 positions are required");
        }

        final var semiMajorAxis = getHorizontalSemiMajorAxis(confidence);
        final var semiMinorAxis = getHorizontalSemiMinorAxis(confidence);
        final var majorAxisAzimuth = getMajorAxisAzimuth();
        final var cos = Math.cos(majorAxisAzimuth);
        final var sin = Math.sin(majorAxisAzimuth);

        return IntStream.range(0, numberOfPositions).mapToObj(i -> {
            final var t = 2.0 * Math.PI * i / numberOfPositions;
            final var alongMajor = semiMajorAxis * Math.cos(t);
            // the minor axis is at -90 degrees of the major one, so that positions go counter-clockwise
            final var alongMinor = semiMinorAxis * Math.sin(t);
            final var north = alongMajor * cos + alongMinor * sin;
            final var east = alongMajor * sin - alongMinor * cos;
            return destination(Math.atan2(east, north), Math.hypot(north, east));
        }).toList();
    }

    /**
     * Determines whether a position is inside the ellipsoid of a confidence around this one (3 dimensions): whether
     * its squared Mahalanobis distance is not larger than {@code chi2inv(confidence, 3)}.
     *
     * @param position   position resolved on the NED frame.
     * @param confidence confidence of the 3D region, within (0, 1).
     * @return true if the position is inside the region or on its boundary.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, the latitude is not within
     *                                  [-&pi;/2, &pi;/2], the position is within 43 km of the center of the Earth, or
     *                                  confidence is NaN or not within (0, 1).
     */
    public boolean contains(final NEDPosition position, final double confidence) {
        return isInside(getSquaredMahalanobisDistance(position), confidence, DIMENSIONS);
    }

    /**
     * Determines whether a position is inside the ellipsoid of a confidence around this one (3 dimensions): whether
     * its squared Mahalanobis distance is not larger than {@code chi2inv(confidence, 3)}.
     *
     * @param position   position resolved on the ECEF frame.
     * @param confidence confidence of the 3D region, within (0, 1).
     * @return true if the position is inside the region or on its boundary.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, the position is within 43 km of
     *                                  the center of the Earth, or confidence is NaN or not within (0, 1).
     */
    public boolean contains(final ECEFPosition position, final double confidence) {
        return isInside(getSquaredMahalanobisDistance(position), confidence, DIMENSIONS);
    }

    /**
     * Determines whether a position is inside the horizontal ellipse of a confidence around this one (2 dimensions),
     * whatever its height is: whether its horizontal squared Mahalanobis distance is not larger than
     * {@code chi2inv(confidence, 2)}.
     *
     * @param position   position resolved on the NED frame.
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return true if the position is inside the region or on its boundary.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, the latitude is not within
     *                                  [-&pi;/2, &pi;/2], the position is within 43 km of the center of the Earth, or
     *                                  confidence is NaN or not within (0, 1).
     */
    public boolean containsHorizontally(final NEDPosition position, final double confidence) {
        return isInside(getHorizontalSquaredMahalanobisDistance(position), confidence, HORIZONTAL_DIMENSIONS);
    }

    /**
     * Determines whether a position is inside the horizontal ellipse of a confidence around this one (2 dimensions),
     * whatever its height is: whether its horizontal squared Mahalanobis distance is not larger than
     * {@code chi2inv(confidence, 2)}.
     *
     * @param position   position resolved on the ECEF frame.
     * @param confidence confidence of the 2D region, within (0, 1).
     * @return true if the position is inside the region or on its boundary.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, the position is within 43 km of
     *                                  the center of the Earth, or confidence is NaN or not within (0, 1).
     */
    public boolean containsHorizontally(final ECEFPosition position, final double confidence) {
        return isInside(getHorizontalSquaredMahalanobisDistance(position), confidence, HORIZONTAL_DIMENSIONS);
    }

    /**
     * Gets the squared Mahalanobis distance of the residual of a position from this one (3 dimensions). It can be
     * used to rank positions.
     *
     * <p>
     * With NED axes the residual is obtained from the distance and azimuth of the geodesic from this position, and
     * from the difference of heights. With ECEF axes it is the Cartesian difference of both positions.
     *
     * @param position position resolved on the NED frame.
     * @return the squared distance, or {@link Double#POSITIVE_INFINITY} if the residual leaves the directions with
     * spread.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, the latitude is not within
     *                                  [-&pi;/2, &pi;/2], or the position is within 43 km of the center of the Earth.
     */
    public double getSquaredMahalanobisDistance(final NEDPosition position) {
        return squaredDistance(residual(position));
    }

    /**
     * Gets the squared Mahalanobis distance of the residual of a position from this one (3 dimensions). It can be
     * used to rank positions.
     *
     * <p>
     * With NED axes the residual is obtained from the distance and azimuth of the geodesic from this position, and
     * from the difference of heights. With ECEF axes it is the Cartesian difference of both positions.
     *
     * @param position position resolved on the ECEF frame.
     * @return the squared distance, or {@link Double#POSITIVE_INFINITY} if the residual leaves the directions with
     * spread.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, or the position is within 43 km
     *                                  of the center of the Earth.
     */
    public double getSquaredMahalanobisDistance(final ECEFPosition position) {
        return squaredDistance(residual(position));
    }

    /**
     * Gets the squared Mahalanobis distance of the horizontal (north and east) residual of a position from this one
     * (2 dimensions). It can be used to rank positions.
     *
     * <p>
     * With NED axes the residual is obtained from the distance and azimuth of the geodesic from this position, and
     * from the difference of heights. With ECEF axes it is the Cartesian difference of both positions.
     *
     * @param position position resolved on the NED frame.
     * @return the squared distance, or {@link Double#POSITIVE_INFINITY} if the residual leaves the directions with
     * spread.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, the latitude is not within
     *                                  [-&pi;/2, &pi;/2], or the position is within 43 km of the center of the Earth.
     */
    public double getHorizontalSquaredMahalanobisDistance(final NEDPosition position) {
        return horizontalSquaredDistance(residual(position));
    }

    /**
     * Gets the squared Mahalanobis distance of the horizontal (north and east) residual of a position from this one
     * (2 dimensions). It can be used to rank positions.
     *
     * <p>
     * With NED axes the residual is obtained from the distance and azimuth of the geodesic from this position, and
     * from the difference of heights. With ECEF axes it is the Cartesian difference of both positions.
     *
     * @param position position resolved on the ECEF frame.
     * @return the squared distance, or {@link Double#POSITIVE_INFINITY} if the residual leaves the directions with
     * spread.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, or the position is within 43 km
     *                                  of the center of the Earth.
     */
    public double getHorizontalSquaredMahalanobisDistance(final ECEFPosition position) {
        return horizontalSquaredDistance(residual(position));
    }

    /**
     * Gets the confidence of the ellipsoid having a position exactly on its boundary (3 dimensions):
     * {@code chi2cdf(d2, 3)}, where {@code d2} is the squared Mahalanobis distance of the position.
     *
     * @param position position resolved on the NED frame.
     * @return the confidence, within [0, 1], which is 1 for an infinite distance.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, the latitude is not within
     *                                  [-&pi;/2, &pi;/2], or the position is within 43 km of the center of the Earth.
     */
    public double getConfidenceLevel(final NEDPosition position) {
        return PrincipalAxes.confidence(getSquaredMahalanobisDistance(position), DIMENSIONS);
    }

    /**
     * Gets the confidence of the ellipsoid having a position exactly on its boundary (3 dimensions):
     * {@code chi2cdf(d2, 3)}, where {@code d2} is the squared Mahalanobis distance of the position.
     *
     * @param position position resolved on the ECEF frame.
     * @return the confidence, within [0, 1], which is 1 for an infinite distance.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, or the position is within 43 km
     *                                  of the center of the Earth.
     */
    public double getConfidenceLevel(final ECEFPosition position) {
        return PrincipalAxes.confidence(getSquaredMahalanobisDistance(position), DIMENSIONS);
    }

    /**
     * Gets the confidence of the horizontal ellipse having a position exactly on its boundary (2 dimensions):
     * {@code chi2cdf(d2, 2)}, where {@code d2} is the horizontal squared Mahalanobis distance of the position.
     *
     * @param position position resolved on the NED frame.
     * @return the confidence, within [0, 1], which is 1 for an infinite distance.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, the latitude is not within
     *                                  [-&pi;/2, &pi;/2], or the position is within 43 km of the center of the Earth.
     */
    public double getHorizontalConfidenceLevel(final NEDPosition position) {
        return PrincipalAxes.confidence(getHorizontalSquaredMahalanobisDistance(position), HORIZONTAL_DIMENSIONS);
    }

    /**
     * Gets the confidence of the horizontal ellipse having a position exactly on its boundary (2 dimensions):
     * {@code chi2cdf(d2, 2)}, where {@code d2} is the horizontal squared Mahalanobis distance of the position.
     *
     * @param position position resolved on the ECEF frame.
     * @return the confidence, within [0, 1], which is 1 for an infinite distance.
     * @throws IllegalArgumentException if position is null, a coordinate is not finite, or the position is within 43 km
     *                                  of the center of the Earth.
     */
    public double getHorizontalConfidenceLevel(final ECEFPosition position) {
        return PrincipalAxes.confidence(getHorizontalSquaredMahalanobisDistance(position), HORIZONTAL_DIMENSIONS);
    }

    /**
     * Gets this value with the axes of the requested frame.
     *
     * @param requested requested frame.
     * @return this instance if it already has the requested frame, otherwise a new one.
     */
    private PositionWithCovariance withFrameType(final FrameType requested) {
        return frameType == requested ? this : new PositionWithCovariance(this, requested);
    }

    /**
     * Computes the residual of a position from this one, resolved in the NED axes at this position.
     *
     * @param position position resolved on the NED frame.
     * @return the north, east and down residuals (m).
     * @throws IllegalArgumentException if the position is not valid.
     */
    private double[] residual(final NEDPosition position) {
        if (position == null) {
            throw new IllegalArgumentException(POSITION_REQUIRED);
        }
        checkNedCoordinates(position);

        final var ecef = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, ecef);
        checkDistanceToEarthCenter(ecef);

        return residual(position, ecef);
    }

    /**
     * Computes the residual of a position from this one, resolved in the NED axes at this position.
     *
     * @param position position resolved on the ECEF frame.
     * @return the north, east and down residuals (m).
     * @throws IllegalArgumentException if the position is not valid.
     */
    private double[] residual(final ECEFPosition position) {
        if (position == null) {
            throw new IllegalArgumentException(POSITION_REQUIRED);
        }
        checkCoordinates(position.getX(), position.getY(), position.getZ());
        checkDistanceToEarthCenter(position);

        final var ned = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(position, ned);

        return residual(ned, position);
    }

    /**
     * Computes the residual of a valid position from this one, as the covariance of the frame is expressed.
     *
     * @param ned  position resolved on the NED frame.
     * @param ecef the same position resolved on the ECEF frame.
     * @return the north, east and down residuals (m).
     */
    private double[] residual(final NEDPosition ned, final ECEFPosition ecef) {
        if (frameType == FrameType.LOCAL_NAVIGATION_FRAME) {
            final var data = geodesic.inverse(nedPosition, ned);
            final var distance = data.getDistanceMeters();
            final var azimuth = data.getInitialAzimuth();
            return new double[]{distance * Math.cos(azimuth), distance * Math.sin(azimuth),
                    nedPosition.getHeight() - ned.getHeight()};
        }

        final var rotation = CoordinateTransformation.ecefToNedMatrix(nedPosition.getLatitude(),
                nedPosition.getLongitude());
        final var difference = new double[]{ecef.getX() - ecefPosition.getX(), ecef.getY() - ecefPosition.getY(),
                ecef.getZ() - ecefPosition.getZ()};
        final var result = new double[DIMENSIONS];
        for (var i = 0; i < DIMENSIONS; i++) {
            for (var j = 0; j < DIMENSIONS; j++) {
                result[i] += rotation.getElementAt(i, j) * difference[j];
            }
        }
        return result;
    }

    /**
     * Computes the squared Mahalanobis distance of a residual.
     *
     * @param residual north, east and down residuals (m).
     * @return the squared distance, possibly infinite.
     */
    private double squaredDistance(final double[] residual) {
        return axes.squaredDistance(residual, residualTolerance(axes));
    }

    /**
     * Computes the horizontal squared Mahalanobis distance of a residual.
     *
     * @param residual north, east and down residuals (m).
     * @return the squared distance of the north and east residuals, possibly infinite.
     */
    private double horizontalSquaredDistance(final double[] residual) {
        final var horizontal = Arrays.copyOf(residual, HORIZONTAL_DIMENSIONS);
        return horizontalAxes.squaredDistance(horizontal, residualTolerance(horizontalAxes));
    }

    /**
     * Computes the position reached from this one along a geodesic.
     *
     * @param azimuth  initial azimuth (rad).
     * @param distance distance on the surface of the ellipsoid (m).
     * @return the reached position, at the height of this one.
     */
    private NEDPosition destination(final double azimuth, final double distance) {
        final var data = geodesic.destination(nedPosition.getLatitude(), nedPosition.getLongitude(), azimuth,
                distance);
        return new NEDPosition(data.getEndLatitude(), data.getEndLongitude(), nedPosition.getHeight());
    }

    /**
     * Checks that an azimuth is finite.
     *
     * @param azimuth azimuth to be checked (rad).
     * @throws IllegalArgumentException if azimuth is NaN or infinite.
     */
    private static void checkAzimuth(final double azimuth) {
        if (!Double.isFinite(azimuth)) {
            throw new IllegalArgumentException("azimuth must be finite");
        }
    }

    /**
     * Converts an azimuth into radians.
     *
     * @param azimuth azimuth to be converted.
     * @return the azimuth in radians.
     * @throws IllegalArgumentException if azimuth is null.
     */
    private static double radians(final Angle azimuth) {
        if (azimuth == null) {
            throw new IllegalArgumentException("azimuth is required");
        }
        return AngleConverter.convert(azimuth.getValue().doubleValue(), azimuth.getUnit(), AngleUnit.RADIANS);
    }

    /**
     * Checks that no constructor argument is null.
     *
     * @param position   position.
     * @param covariance covariance.
     * @param geodesic   geodesic.
     * @throws IllegalArgumentException if any argument is null.
     */
    private static void checkNotNull(final Object position, final Matrix covariance, final Geodesic geodesic) {
        if (position == null || covariance == null || geodesic == null) {
            throw new IllegalArgumentException("position, covariance and geodesic are required");
        }
    }

    /**
     * Checks that the coordinates of a position are finite.
     *
     * @param coordinates coordinates to be checked.
     * @throws IllegalArgumentException if any coordinate is NaN or infinite.
     */
    private static void checkCoordinates(final double... coordinates) {
        if (!Arrays.stream(coordinates).allMatch(Double::isFinite)) {
            throw new IllegalArgumentException("coordinates must be finite");
        }
    }

    /**
     * Checks the coordinates of a position resolved on the NED frame.
     *
     * @param position position to be checked.
     * @throws IllegalArgumentException if any coordinate is not finite, or the latitude is not within
     *                                  [-&pi;/2, &pi;/2].
     */
    private static void checkNedCoordinates(final NEDPosition position) {
        checkCoordinates(position.getLatitude(), position.getLongitude(), position.getHeight());
        if (Math.abs(position.getLatitude()) > Math.PI / 2.0) {
            throw new IllegalArgumentException("latitude must be within [-pi/2, pi/2]");
        }
    }

    /**
     * Checks that a position is not too close to the center of the Earth, and that its distance to the center is
     * finite. Coordinates above about 1e154 m are finite, but their distance overflows.
     *
     * @param position position having finite coordinates.
     * @throws IllegalArgumentException if the position is within 43 km of the center of the Earth, or its distance to
     *                                  it is not finite.
     */
    private static void checkDistanceToEarthCenter(final ECEFPosition position) {
        final var norm = position.getNorm();
        if (!Double.isFinite(norm) || norm < ECEFtoNEDPositionConverter.MIN_DISTANCE_TO_EARTH_CENTER) {
            throw new IllegalArgumentException(
                    "distance of the position to the center of the Earth must be finite and at least 43 km");
        }
    }

    /**
     * Determines whether a squared Mahalanobis distance is within the region of a confidence.
     *
     * @param squaredDistance squared Mahalanobis distance, possibly infinite.
     * @param confidence      confidence of the region, within (0, 1).
     * @param dimensions      number of dimensions of the region.
     * @return true if it is inside or on the boundary.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    private static boolean isInside(final double squaredDistance, final double confidence, final int dimensions) {
        final var factor = PrincipalAxes.factor(confidence, dimensions);
        return squaredDistance <= factor * factor;
    }

    /**
     * Computes the largest residual accepted along the directions without spread.
     *
     * @param principalAxes principal axes of the covariance.
     * @return the tolerance (m).
     */
    private static double residualTolerance(final PrincipalAxes principalAxes) {
        return Math.max(MIN_RESIDUAL_TOLERANCE,
                RELATIVE_RESIDUAL_TOLERANCE * principalAxes.standardDeviations()[0]);
    }

    /**
     * Checks a confidence, excluding 1, which accuracies accept.
     *
     * @param confidence confidence to be checked.
     * @throws IllegalArgumentException if confidence is NaN or not within (0, 1).
     */
    private static void checkConfidence(final double confidence) {
        // computing the factor validates the confidence, whatever the number of dimensions is
        PrincipalAxes.factor(confidence, DIMENSIONS);
    }

    /**
     * Validates a covariance and copies it, making it exactly symmetric.
     *
     * @param covariance covariance to be copied.
     * @return the symmetrized copy.
     * @throws IllegalArgumentException if the covariance is not a valid 3x3 covariance.
     */
    private static Matrix validatedCopy(final Matrix covariance) {
        if (covariance.getRows() != DIMENSIONS || !PrincipalAxes.isValidCovariance(covariance)) {
            throw new IllegalArgumentException(
                    "covariance must be a 3x3, finite, symmetric and positive semi-definite matrix");
        }

        final var result = new Matrix(covariance);
        try {
            result.symmetrize();
        } catch (final WrongSizeException e) {
            // never happens
            throw new IllegalStateException(e);
        }
        return result;
    }

    /**
     * Gets the north and east block of a NED covariance.
     *
     * @param covariance 3x3 NED covariance.
     * @return a new 2x2 matrix.
     */
    private static Matrix horizontalBlock(final Matrix covariance) {
        return covariance.getSubmatrix(0, 0, HORIZONTAL_DIMENSIONS - 1, HORIZONTAL_DIMENSIONS - 1);
    }

    /**
     * Computes the principal axes of the north and east block of a NED covariance.
     *
     * @param covariance 3x3 NED covariance.
     * @return the horizontal principal axes.
     */
    private static PrincipalAxes horizontalAxesOf(final Matrix covariance) {
        return PrincipalAxes.of2D(horizontalBlock(covariance));
    }

    /**
     * Computes the standard deviation along an axis.
     *
     * @param covariance covariance resolved in the axes.
     * @param axis       index of the axis.
     * @return the standard deviation, taking as zero a variance that rounding left slightly negative.
     */
    private static double standardDeviation(final Matrix covariance, final int axis) {
        return Math.sqrt(Math.max(0.0, covariance.getElementAt(axis, axis)));
    }

    /**
     * Creates a distance expressed in meters.
     *
     * @param value value in meters.
     * @return the distance.
     */
    private static Distance meters(final double value) {
        return new Distance(value, DistanceUnit.METER);
    }
}
