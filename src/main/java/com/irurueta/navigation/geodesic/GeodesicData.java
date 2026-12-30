/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.geodesic;

import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.units.Angle;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;

/**
 * The results of geodesic calculations.
 * This is used to return the results for a geodesic between point 1 (<i>lat1</i>, <i>lon1</i>)
 * and point 2 (<i>lat2</i>, <i>lon2</i>).
 * Fields that have not been set will be filled with Double.NaN.
 * The returned GeodesicData objects always include the parameters provided to
 * {@link Geodesic#direct(double, double, double, double)} and
 * {@link Geodesic#inverse(double, double, double, double)} and it always includes the field
 * <i>a12</i>.
 * <p>
 * Getters named after GeographicLib's symbols (such as {@link #getLat1()}, {@link #getAzi1()} or
 * {@link #getA12()}) express angles in <b>degrees</b>. Getters with descriptive names (such as
 * {@link #getStartLatitude()}, {@link #getInitialAzimuth()} or {@link #getArcLength()}) express angles in
 * <b>radians</b>. Lengths are always expressed in meters and areas in square meters.
 * <p>
 * Results are read-only for callers: values are only set within this package.
 */
public class GeodesicData {

    /**
     * Height of a point lying on the surface of the ellipsoid (meters).
     */
    private static final double SURFACE_HEIGHT = 0.0;

    /**
     * Latitude of point 1 (degrees).
     */
    private double lat1;

    /**
     * Longitude of point 1 (degrees).
     */
    private double lon1;

    /**
     * Azimuth at point 1 (degrees).
     */
    private double azi1;

    /**
     * Latitude of point 2 (degrees).
     */
    private double lat2;

    /**
     * Longitude of point 2 (degrees).
     */
    private double lon2;

    /**
     * Azimuth at point 2 (degrees).
     */
    private double azi2;

    /**
     * Distance between point 1 and point 2 (meters).
     */
    private double s12;

    /**
     * Arc length on the auxiliary sphere between point 1 and point 2 (degrees).
     */
    private double a12;

    /**
     * Reduced length of geodesic (meters).
     */
    private double m12;

    /**
     * Geodesic scale of point 2 relative to point 1 (dimensionless).
     */
    private double scaleM12;

    /**
     * Geodesic scale of point 1 relative to point 2 (dimensionless).
     */
    private double scaleM21;

    /**
     * Area under the geodesic (meters<sup>2</sup>).
     */
    private double areaS12;

    /**
     * Constructor.
     * Initialize all the fields to Double.NaN.
     */
    public GeodesicData() {
        lat1 = lon1 = azi1 = lat2 = lon2 = azi2 = s12 = a12 = m12 = scaleM12 = scaleM21 = areaS12 = Double.NaN;
    }

    /**
     * Gets latitude of point 1 (degrees).
     *
     * @return latitude of point 1.
     */
    public double getLat1() {
        return lat1;
    }

    /**
     * Gets longitude of point 1 (degrees).
     *
     * @return longitude of point 1.
     */
    public double getLon1() {
        return lon1;
    }

    /**
     * Gets azimuth at point 1 (degrees).
     *
     * @return azimuth at point 1.
     */
    public double getAzi1() {
        return azi1;
    }

    /**
     * Gets latitude of point 2 (degrees).
     *
     * @return latitude of point 2.
     */
    public double getLat2() {
        return lat2;
    }

    /**
     * Gets longitude of point 2 (degrees).
     *
     * @return longitude of point 2.
     */
    public double getLon2() {
        return lon2;
    }

    /**
     * Gets azimuth at point 2 (degrees).
     *
     * @return azimuth at point 2.
     */
    public double getAzi2() {
        return azi2;
    }

    /**
     * Gets distance between point 1 and point 2 (meters).
     *
     * @return distance between point 1 and point 2.
     */
    public double getS12() {
        return s12;
    }

    /**
     * Gets arc length on the auxiliary sphere between point 1 and point 2 (degrees).
     *
     * @return arc length on the auxiliary sphere between point 1 and point 2.
     */
    public double getA12() {
        return a12;
    }

    /**
     * Gets reduced length of geodesic (meters).
     *
     * @return reduced length of geodesic.
     */
    public double getM12() {
        return m12;
    }

    /**
     * Gets geodesic scale of point 2 relative to point 1 (dimensionless).
     *
     * @return geodesic scale of point 2 relative to point 1.
     */
    public double getScaleM12() {
        return scaleM12;
    }

    /**
     * Gets geodesic scale of point 1 relative to point 2 (dimensionless).
     *
     * @return geodesic scale of point 1 relative to point 2.
     */
    public double getScaleM21() {
        return scaleM21;
    }

    /**
     * Gets area under the geodesic (meter<sup>2</sup>).
     *
     * @return area under the geodesic.
     */
    public double getAreaS12() {
        return areaS12;
    }

    /**
     * Gets latitude of the start point (point 1), expressed in radians.
     *
     * @return latitude of the start point in radians, or {@code NaN} if not computed.
     */
    public double getStartLatitude() {
        return Math.toRadians(lat1);
    }

    /**
     * Gets longitude of the start point (point 1), expressed in radians.
     *
     * @return longitude of the start point in radians, or {@code NaN} if not computed.
     */
    public double getStartLongitude() {
        return Math.toRadians(lon1);
    }

    /**
     * Gets position of the start point, with latitude and longitude expressed in radians. Height is set to 0.0
     * meters, since the point lies on the surface of the ellipsoid. Coordinates that were not computed are
     * {@code NaN}.
     *
     * @param result instance where the position will be stored; must not be {@code null}.
     * @return the provided result instance.
     */
    public NEDPosition getStartPosition(final NEDPosition result) {
        result.setCoordinates(getStartLatitude(), getStartLongitude(), SURFACE_HEIGHT);
        return result;
    }

    /**
     * Gets latitude of the end point (point 2), expressed in radians.
     *
     * @return latitude of the end point in radians, or {@code NaN} if not computed.
     */
    public double getEndLatitude() {
        return Math.toRadians(lat2);
    }

    /**
     * Gets longitude of the end point (point 2), expressed in radians.
     *
     * @return longitude of the end point in radians, or {@code NaN} if not computed.
     */
    public double getEndLongitude() {
        return Math.toRadians(lon2);
    }

    /**
     * Gets position of the end point, with latitude and longitude expressed in radians. Height is set to 0.0
     * meters, since the point lies on the surface of the ellipsoid. Coordinates that were not computed are
     * {@code NaN}.
     *
     * @param result instance where the position will be stored; must not be {@code null}.
     * @return the provided result instance.
     */
    public NEDPosition getEndPosition(final NEDPosition result) {
        result.setCoordinates(getEndLatitude(), getEndLongitude(), SURFACE_HEIGHT);
        return result;
    }

    /**
     * Gets initial azimuth, at the start point, expressed in radians.
     *
     * @return initial azimuth in radians, or {@code NaN} if not computed.
     */
    public double getInitialAzimuth() {
        return Math.toRadians(azi1);
    }

    /**
     * Gets initial azimuth, at the start point, as an angle expressed in radians.
     *
     * @return a new angle in radians, whose value is {@code NaN} if not computed.
     */
    public Angle getInitialAzimuthAngle() {
        return new Angle(getInitialAzimuth(), AngleUnit.RADIANS);
    }

    /**
     * Gets final azimuth, at the end point, expressed in radians.
     *
     * @return final azimuth in radians, or {@code NaN} if not computed.
     */
    public double getFinalAzimuth() {
        return Math.toRadians(azi2);
    }

    /**
     * Gets final azimuth, at the end point, as an angle expressed in radians.
     *
     * @return a new angle in radians, whose value is {@code NaN} if not computed.
     */
    public Angle getFinalAzimuthAngle() {
        return new Angle(getFinalAzimuth(), AngleUnit.RADIANS);
    }

    /**
     * Gets distance between the start and end points, expressed in meters.
     *
     * @return distance in meters, or {@code NaN} if not computed.
     */
    public double getDistanceMeters() {
        return s12;
    }

    /**
     * Gets distance between the start and end points, as a distance expressed in meters.
     *
     * @return a new distance in meters, whose value is {@code NaN} if not computed.
     */
    public Distance getDistance() {
        return new Distance(s12, DistanceUnit.METER);
    }

    /**
     * Gets distance between the start and end points, storing it in the provided instance expressed in meters. Its
     * value is {@code NaN} if the distance was not computed.
     *
     * @param result instance where the distance will be stored; must not be {@code null}.
     * @return the provided result instance.
     */
    public Distance getDistance(final Distance result) {
        result.setValue(s12);
        result.setUnit(DistanceUnit.METER);
        return result;
    }

    /**
     * Gets arc length on the auxiliary sphere between the start and end points, expressed in radians.
     *
     * @return arc length in radians, or {@code NaN} if not computed.
     */
    public double getArcLength() {
        return Math.toRadians(a12);
    }

    /**
     * Gets arc length on the auxiliary sphere between the start and end points, as an angle expressed in
     * radians.
     *
     * @return a new angle in radians, whose value is {@code NaN} if not computed.
     */
    public Angle getArcLengthAngle() {
        return new Angle(getArcLength(), AngleUnit.RADIANS);
    }

    /**
     * Gets reduced length of the geodesic, expressed in meters.
     *
     * @return reduced length in meters, or {@code NaN} if not computed.
     */
    public double getReducedLength() {
        return m12;
    }

    /**
     * Gets geodesic scale of the end point relative to the start point (dimensionless).
     *
     * @return forward geodesic scale, or {@code NaN} if not computed.
     */
    public double getForwardScale() {
        return scaleM12;
    }

    /**
     * Gets geodesic scale of the start point relative to the end point (dimensionless).
     *
     * @return backward geodesic scale, or {@code NaN} if not computed.
     */
    public double getBackwardScale() {
        return scaleM21;
    }

    /**
     * Gets area under the geodesic, expressed in square meters.
     *
     * @return area in square meters, or {@code NaN} if not computed.
     */
    public double getArea() {
        return areaS12;
    }

    /**
     * Sets latitude of point 1 (degrees).
     *
     * @param lat1 latitude of point 1.
     */
    void setLat1(final double lat1) {
        this.lat1 = lat1;
    }

    /**
     * Sets longitude of point 1 (degrees).
     *
     * @param lon1 longitude of point 1.
     */
    void setLon1(final double lon1) {
        this.lon1 = lon1;
    }

    /**
     * Sets azimuth at point 1 (degrees).
     *
     * @param azi1 azimuth at point 1.
     */
    void setAzi1(final double azi1) {
        this.azi1 = azi1;
    }

    /**
     * Sets latitude of point 2 (degrees).
     *
     * @param lat2 latitude of point 2.
     */
    void setLat2(final double lat2) {
        this.lat2 = lat2;
    }

    /**
     * Sets longitude of point 2 (degrees).
     *
     * @param lon2 longitude of point 2.
     */
    void setLon2(final double lon2) {
        this.lon2 = lon2;
    }

    /**
     * Sets azimuth at point 2 (degrees).
     *
     * @param azi2 azimuth at point 2.
     */
    void setAzi2(final double azi2) {
        this.azi2 = azi2;
    }

    /**
     * Sets distance between point 1 and point 2 (meters).
     *
     * @param s12 distance between point 1 and point 2.
     */
    void setS12(final double s12) {
        this.s12 = s12;
    }

    /**
     * Sets arc length on the auxiliary sphere between point 1 and point 2 (degrees).
     *
     * @param a12 arc length on the auxiliary sphere between point 1 and point 2.
     */
    void setA12(final double a12) {
        this.a12 = a12;
    }

    /**
     * Sets reduced length of geodesic (meters).
     *
     * @param m12 reduced length of geodesic.
     */
    void setM12(final double m12) {
        this.m12 = m12;
    }

    /**
     * Sets geodesic scale of point 2 relative to point 1 (dimensionless).
     *
     * @param scaleM12 geodesic scale of point 2 relative to point 1.
     */
    void setScaleM12(final double scaleM12) {
        this.scaleM12 = scaleM12;
    }

    /**
     * Sets geodesic scale of point 1 relative to point 2 (dimensionless).
     *
     * @param scaleM21 geodesic scale of point 1 relative to point 2.
     */
    void setScaleM21(final double scaleM21) {
        this.scaleM21 = scaleM21;
    }

    /**
     * Sets area under the geodesic (meter<sup>2</sup>).
     *
     * @param areaS12 area under the geodesic.
     */
    void setAreaS12(final double areaS12) {
        this.areaS12 = areaS12;
    }
}
