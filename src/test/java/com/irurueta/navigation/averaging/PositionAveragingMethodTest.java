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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

/**
 * Tests for {@link PositionAveragingMethod}.
 */
class PositionAveragingMethodTest {

    /**
     * Checks that the enum contains exactly the three expected methods.
     */
    @Test
    void values_whenCalled_returnsAllMethods() {
        final var expected = new PositionAveragingMethod[] {
                PositionAveragingMethod.ECEF,
                PositionAveragingMethod.N_VECTOR,
                PositionAveragingMethod.GEODESIC
        };

        assertArrayEquals(expected, PositionAveragingMethod.values());
    }

    /**
     * Checks that each method is recovered from its name.
     *
     * @param method method whose name is looked up.
     */
    @ParameterizedTest
    @EnumSource(PositionAveragingMethod.class)
    void valueOf_whenNameOfMethod_returnsSameMethod(final PositionAveragingMethod method) {
        assertSame(method, PositionAveragingMethod.valueOf(method.name()));
    }
}
