/*
 * Copyright (C) 2019 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.frames.converters;

import com.irurueta.navigation.Constants;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.ECEFVelocity;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.NEDVelocity;

/**
 * Converts cartesian to curvilinear position and velocity resolving axes
 * from ECEF to NED.
 * This implementation is based on the equations defined in "Principles of GNSS, Inertial, and Multi-sensor
 * Integrated Navigation Systems, Second Edition" and on the companion software available at:
 * <a href="https://github.com/ymjdz/MATLAB-Codes/blob/master/pv_ECEF_to_NED.m">
 *     https://github.com/ymjdz/MATLAB-Codes/blob/master/pv_ECEF_to_NED.m
 * </a>
 */
public class ECEFtoNEDPositionVelocityConverter {

    /**
     * The equatorial radius of WGS84 ellipsoid (6378137 m) defining Earth's shape.
     */
    public static final double EARTH_EQUATORIAL_RADIUS_WGS84 = Constants.EARTH_EQUATORIAL_RADIUS_WGS84;

    /**
     * Earth eccentricity as defined on the WGS84 ellipsoid.
     */
    public static final double EARTH_ECCENTRICITY_WGS84 = Constants.EARTH_ECCENTRICITY_WGS84;

    /**
     * Converts cartesian to curvilinear position and velocity resolving axes
     * from ECEF to NED.
     *
     * @param sourcePosition      source position resolved on ECEF frame.
     * @param sourceVelocity      source velocity resolved on ECEF frame.
     * @param destinationPosition instance where position resolved on NED frame will
     *                            be stored.
     * @param destinationVelocity instance where velocity resolved on NED frame will
     *                            be stored.
     */
    public void convert(final ECEFPosition sourcePosition,
                        final ECEFVelocity sourceVelocity,
                        final NEDPosition destinationPosition,
                        final NEDVelocity destinationVelocity) {
        convertECEFtoNED(sourcePosition, sourceVelocity, destinationPosition, destinationVelocity);
    }

    /**
     * Converts cartesian to curvilinear position and velocity resolving axes
     * from ECEF to NED.
     *
     * @param x                   x cartesian coordinate of body frame expressed in meters (m).
     * @param y                   y cartesian coordinate of body frame expressed in meters (m).
     * @param z                   z cartesian coordinate of body frame expressed in meters (m).
     * @param vx                  x coordinate of body velocity expressed in meters per second (m/s).
     * @param vy                  y coordinate of body velocity expressed in meters per second (m/s).
     * @param vz                  z coordinate of body velocity expressed in meters per second (m/s).
     * @param destinationPosition instance where position resolved on NED frame will
     *                            be stored.
     * @param destinationVelocity instance where velocity resolved on NED frame will
     *                            be stored.
     */
    public void convert(final double x, final double y, final double z,
                        final double vx, final double vy, final double vz,
                        final NEDPosition destinationPosition, final NEDVelocity destinationVelocity) {
        convertECEFtoNED(x, y, z, vx, vy, vz, destinationPosition, destinationVelocity);
    }

    /**
     * Converts cartesian to curvilinear position and velocity resolving axes
     * from ECEF to NED.
     *
     * @param sourcePosition      source position resolved on ECEF frame.
     * @param sourceVelocity      source velocity resolved on ECEF frame.
     * @param destinationPosition instance where position resolved on NED frame will
     *                            be stored.
     * @param destinationVelocity instance where velocity resolved on NED frame will
     *                            be stored.
     */
    public static void convertECEFtoNED(final ECEFPosition sourcePosition,
                                        final ECEFVelocity sourceVelocity,
                                        final NEDPosition destinationPosition,
                                        final NEDVelocity destinationVelocity) {
        convertECEFtoNED(sourcePosition.getX(), sourcePosition.getY(),
                sourcePosition.getZ(), sourceVelocity.getVx(), sourceVelocity.getVy(),
                sourceVelocity.getVz(), destinationPosition, destinationVelocity);
    }

    /**
     * Converts cartesian to curvilinear position and velocity resolving axes
     * from ECEF to NED.
     * <p>
     * Position is converted by {@link ECEFtoNEDPositionConverter}. Results are finite on the polar axis
     * (x = y = 0), where latitude is &plusmn;PI/2 and longitude is arbitrary but finite. No object is created.
     *
     * @param x                   x cartesian coordinate of body frame expressed in meters (m).
     * @param y                   y cartesian coordinate of body frame expressed in meters (m).
     * @param z                   z cartesian coordinate of body frame expressed in meters (m).
     * @param vx                  x coordinate of body velocity expressed in meters per second (m/s).
     * @param vy                  y coordinate of body velocity expressed in meters per second (m/s).
     * @param vz                  z coordinate of body velocity expressed in meters per second (m/s).
     * @param destinationPosition instance where position resolved on NED frame will
     *                            be stored.
     * @param destinationVelocity instance where velocity resolved on NED frame will
     *                            be stored.
     */
    public static void convertECEFtoNED(final double x, final double y, final double z,
                                        final double vx, final double vy, final double vz,
                                        final NEDPosition destinationPosition, final NEDVelocity destinationVelocity) {

        ECEFtoNEDPositionConverter.convertECEFtoNED(x, y, z, destinationPosition);

        final var latitude = destinationPosition.getLatitude();
        final var longitude = destinationPosition.getLongitude();
        final var cosLat = Math.cos(latitude);
        final var sinLat = Math.sin(latitude);
        final var cosLong = Math.cos(longitude);
        final var sinLong = Math.sin(longitude);

        // Transform velocity using (2.73) with the ECEF to NED rotation of (2.150). Terms are added in the same
        // order as a matrix product does, starting from zero, so that results (including signed zeros) match it
        final var vn = 0.0 + -sinLat * cosLong * vx + -sinLat * sinLong * vy + cosLat * vz;
        final var ve = 0.0 + -sinLong * vx + cosLong * vy + 0.0 * vz;
        final var vd = 0.0 + -cosLat * cosLong * vx + -cosLat * sinLong * vy + -sinLat * vz;

        destinationVelocity.setCoordinates(vn, ve, vd);
    }
}
