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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

import com.irurueta.navigation.NavigationException;
import org.junit.jupiter.api.Test;

/**
 * Tests for {@link PositionAveragingException}.
 */
class PositionAveragingExceptionTest {

    /**
     * Message used to build exceptions.
     */
    private static final String MESSAGE = "message";

    /**
     * Checks that the empty constructor creates a navigation exception without message nor cause.
     */
    @Test
    void constructor_whenNoArguments_hasNoMessageNorCause() {
        final NavigationException ex = new PositionAveragingException();

        assertNull(ex.getMessage());
        assertNull(ex.getCause());
    }

    /**
     * Checks that the message constructor keeps the message.
     */
    @Test
    void constructor_whenMessage_keepsMessage() {
        final var ex = new PositionAveragingException(MESSAGE);

        assertEquals(MESSAGE, ex.getMessage());
        assertNull(ex.getCause());
    }

    /**
     * Checks that the message and cause constructor keeps both of them.
     */
    @Test
    void constructor_whenMessageAndCause_keepsBoth() {
        final var cause = new Exception();

        final var ex = new PositionAveragingException(MESSAGE, cause);

        assertEquals(MESSAGE, ex.getMessage());
        assertSame(cause, ex.getCause());
    }

    /**
     * Checks that the cause constructor keeps the cause.
     */
    @Test
    void constructor_whenCause_keepsCause() {
        final var cause = new Exception();

        final var ex = new PositionAveragingException(cause);

        assertSame(cause, ex.getCause());
    }
}
