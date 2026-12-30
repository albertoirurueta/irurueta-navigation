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

import java.util.Collections;
import java.util.EnumSet;
import java.util.Set;

/**
 * Quantities that geodesic calculations can compute.
 * <p>
 * A set of these values selects the results returned by the methods of {@link Geodesic} and {@link GeodesicLine}
 * that solve the direct and inverse problems, and the capabilities of a {@link GeodesicLine}, i.e. the quantities
 * that can be requested to it. Angles of the results are expressed in degrees, lengths in meters and areas in square
 * meters.
 */
public enum GeodesicOutput {

    /**
     * Latitude of point 2, <i>lat2</i> (degrees). Lines always have this capability.
     */
    LATITUDE(GeodesicMask.LATITUDE),

    /**
     * Longitude of point 2, <i>lon2</i> (degrees).
     */
    LONGITUDE(GeodesicMask.LONGITUDE),

    /**
     * Azimuths <i>azi1</i> and <i>azi2</i> (degrees). Lines always have this capability.
     */
    AZIMUTH(GeodesicMask.AZIMUTH),

    /**
     * Distance between point 1 and point 2, <i>s12</i> (meters).
     */
    DISTANCE(GeodesicMask.DISTANCE),

    /**
     * Reduced length of the geodesic, <i>m12</i> (meters).
     */
    REDUCED_LENGTH(GeodesicMask.REDUCED_LENGTH),

    /**
     * Geodesic scales <i>M12</i> and <i>M21</i> (dimensionless).
     */
    GEODESIC_SCALE(GeodesicMask.GEODESIC_SCALE),

    /**
     * Area between the geodesic and the equator, <i>S12</i> (square meters).
     */
    AREA(GeodesicMask.AREA),

    /**
     * Unroll <i>lon2</i>, so that <i>lon2</i> &minus; <i>lon1</i> (degrees) indicates how many times and in what
     * sense the geodesic encircles the ellipsoid, instead of reducing longitudes to the range
     * [&minus;180&deg;, 180&deg;]. Lines always have this capability.
     */
    LONG_UNROLL(GeodesicMask.LONG_UNROLL);

    /**
     * Value of {@link GeodesicMask} of this output, including the capability bits it needs.
     */
    private final int mask;

    /**
     * Constructor.
     *
     * @param mask value of {@link GeodesicMask} of this output.
     */
    GeodesicOutput(final int mask) {
        this.mask = mask;
    }

    /**
     * Converts a set of outputs into a bit mask.
     *
     * @param outputs outputs to be converted.
     * @return bitor'ed combination of the {@link GeodesicMask} values of the outputs.
     */
    static int toMask(final Set<GeodesicOutput> outputs) {
        var result = GeodesicMask.NONE;
        for (final var output : outputs) {
            result |= output.mask;
        }
        return result;
    }

    /**
     * Converts a bit mask into a set of outputs. Only output bits are compared, because several outputs share
     * capability bits.
     *
     * @param mask bitor'ed combination of {@link GeodesicMask} values.
     * @return unmodifiable set of the outputs contained in the mask.
     */
    static Set<GeodesicOutput> fromMask(final int mask) {
        final var outputMask = mask & GeodesicMask.OUT_MASK;
        final var result = EnumSet.noneOf(GeodesicOutput.class);
        for (final var output : values()) {
            if ((outputMask & output.mask) != 0) {
                result.add(output);
            }
        }
        return Collections.unmodifiableSet(result);
    }
}
