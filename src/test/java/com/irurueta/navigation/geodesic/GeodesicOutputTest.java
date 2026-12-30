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

import org.junit.jupiter.api.Test;

import java.util.EnumSet;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

class GeodesicOutputTest {

    @Test
    void toMask_whenSingleOutput_fromMaskReturnsSameOutput() {
        for (final var output : GeodesicOutput.values()) {
            final var outputs = Set.of(output);

            assertEquals(outputs, GeodesicOutput.fromMask(GeodesicOutput.toMask(outputs)));
        }
    }

    @Test
    void toMask_whenAllOutputs_fromMaskReturnsAll() {
        final var outputs = EnumSet.allOf(GeodesicOutput.class);

        assertEquals(outputs, GeodesicOutput.fromMask(GeodesicOutput.toMask(outputs)));
    }

    @Test
    void toMask_whenNoOutputs_fromMaskReturnsEmptySet() {
        final var mask = GeodesicOutput.toMask(Set.of());

        assertEquals(GeodesicMask.NONE, mask);
        assertEquals(Set.of(), GeodesicOutput.fromMask(mask));
    }

    @Test
    void fromMask_whenOnlyCapabilityBits_returnsEmptySet() {
        final var capabilityBits = GeodesicMask.CAP_C1 | GeodesicMask.CAP_C1P | GeodesicMask.CAP_C2
                | GeodesicMask.CAP_C3 | GeodesicMask.CAP_C4;

        assertEquals(Set.of(), GeodesicOutput.fromMask(capabilityBits));
    }

    @Test
    void fromMask_whenResultIsModified_throwsUnsupportedOperationException() {
        final var outputs = GeodesicOutput.fromMask(GeodesicMask.STANDARD);

        assertThrows(UnsupportedOperationException.class, () -> outputs.add(GeodesicOutput.AREA));
    }
}
