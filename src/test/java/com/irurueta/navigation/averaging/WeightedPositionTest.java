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

import com.irurueta.navigation.frames.NEDPosition;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

/**
 * Tests for {@link WeightedPosition}.
 */
class WeightedPositionTest {

    /**
     * Weight used in tests.
     */
    private static final double WEIGHT = 2.5;

    /**
     * The values are kept as provided, without copying the position.
     */
    @Test
    void constructor_whenCalled_keepsValuesWithoutCopies() {
        final var position = new NEDPosition();

        final var result = new WeightedPosition(position, WEIGHT);

        assertSame(position, result.position());
        assertEquals(WEIGHT, result.weight());
    }
}
