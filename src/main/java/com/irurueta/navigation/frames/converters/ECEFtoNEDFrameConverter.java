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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.navigation.Constants;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFFrame;
import com.irurueta.navigation.frames.ECIorECEFFrame;
import com.irurueta.navigation.frames.FrameType;
import com.irurueta.navigation.frames.InvalidSourceAndDestinationFrameTypeException;
import com.irurueta.navigation.frames.NEDFrame;
import com.irurueta.navigation.frames.NEDPosition;

/**
 * Converts from ECEF frame to NED frame.
 * This implementation is based on the equations defined in "Principles of GNSS, Inertial, and Multi-sensor
 * Integrated Navigation Systems, Second Edition" and on the companion software available at:
 * <a href="https://github.com/ymjdz/MATLAB-Codes/blob/master/ECEF_to_NED.m">
 *     https://github.com/ymjdz/MATLAB-Codes/blob/master/ECEF_to_NED.m
 * </a>
 */
public class ECEFtoNEDFrameConverter implements FrameConverter<ECEFFrame, NEDFrame> {

    /**
     * The equatorial radius of WGS84 ellipsoid (6378137 m) defining Earth's shape.
     */
    public static final double EARTH_EQUATORIAL_RADIUS_WGS84 = Constants.EARTH_EQUATORIAL_RADIUS_WGS84;

    /**
     * Earth eccentricity as defined on the WGS84 ellipsoid.
     */
    public static final double EARTH_ECCENTRICITY_WGS84 = Constants.EARTH_ECCENTRICITY_WGS84;

    /**
     * Converts source ECEF frame to a new NED frame instance.
     *
     * @param source source frame to convert from.
     * @return a new destination frame instance.
     */
    @Override
    public NEDFrame convertAndReturnNew(final ECEFFrame source) {
        final var result = new NEDFrame();
        convert(source, result);
        return result;
    }

    /**
     * Converts source ECEF frame to destination NED frame.
     *
     * @param source      source frame to convert from.
     * @param destination destination frame instance to convert to.
     */
    @Override
    public void convert(final ECEFFrame source, final NEDFrame destination) {
        convertECEFtoNED(source, destination);
    }

    /**
     * Gets source frame type.
     *
     * @return source frame type.
     */
    @Override
    public FrameType getSourceType() {
        return FrameType.EARTH_CENTERED_EARTH_FIXED_FRAME;
    }

    /**
     * Gets destination frame type.
     *
     * @return destination frame type.
     */
    @Override
    public FrameType getDestinationType() {
        return FrameType.LOCAL_NAVIGATION_FRAME;
    }

    /**
     * Converts source ECEF frame to a new NED frame instance.
     *
     * @param source source frame to convert from.
     * @return a new destination frame instance.
     */
    public static NEDFrame convertECEFtoNEDAndReturnNew(final ECEFFrame source) {
        final var result = new NEDFrame();
        convertECEFtoNED(source, result);
        return result;
    }

    /**
     * Converts source ECEF frame to destination NED frame.
     * <p>
     * Position is converted by {@link ECEFtoNEDPositionConverter}. On the polar axis (x = y = 0) latitude is
     * &plusmn;PI/2 and longitude is arbitrary but finite.
     *
     * @param source      source frame to convert from.
     * @param destination destination frame instance to convert to.
     */
    @SuppressWarnings("DuplicatedCode")
    public static void convertECEFtoNED(final ECEFFrame source, final NEDFrame destination) {
        // Convert position
        final var position = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(source.getX(), source.getY(), source.getZ(), position);
        final var latitude = position.getLatitude();
        final var longitude = position.getLongitude();
        final var height = position.getHeight();

        try {
            // Calculate ECEF to NED coordinate transformation matrix
            final var cen = CoordinateTransformation.ecefToNedMatrix(latitude, longitude);

            // Transform velocity using (2.73)
            final var vx = source.getVx();
            final var vy = source.getVy();
            final var vz = source.getVz();
            final var vEbe = new Matrix(ECIorECEFFrame.NUM_VELOCITY_COORDINATES, 1);
            vEbe.setElementAtIndex(0, vx);
            vEbe.setElementAtIndex(1, vy);
            vEbe.setElementAtIndex(2, vz);

            final var vEbn = cen.multiplyAndReturnNew(vEbe);
            final var vn = vEbn.getElementAtIndex(0);
            final var ve = vEbn.getElementAtIndex(1);
            final var vd = vEbn.getElementAtIndex(2);

            // Transform attitude using (2.15)
            final var cbe = source.getCoordinateTransformation().getMatrix();
            // cen is now cbn
            cen.multiply(cbe);

            final var c = new CoordinateTransformation(cen, FrameType.BODY_FRAME, FrameType.LOCAL_NAVIGATION_FRAME);

            // Set result
            destination.setLatitude(latitude);
            destination.setLongitude(longitude);
            destination.setHeight(height);

            destination.setVn(vn);
            destination.setVe(ve);
            destination.setVd(vd);

            destination.setCoordinateTransformation(c);

        } catch (final WrongSizeException | InvalidRotationMatrixException
                | InvalidSourceAndDestinationFrameTypeException ignore) {
            // never happens
        }
    }
}
