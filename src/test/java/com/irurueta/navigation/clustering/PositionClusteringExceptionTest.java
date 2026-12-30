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
package com.irurueta.navigation.clustering;

import com.irurueta.navigation.NavigationException;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

/**
 * Tests for {@link PositionClusteringException}.
 */
class PositionClusteringExceptionTest {

    /**
     * Message of the exceptions.
     */
    private static final String MESSAGE = "message";

    /**
     * An exception without arguments has no message nor cause, and it is a navigation exception.
     */
    @Test
    void constructor_whenNoArguments_hasNoMessageNorCause() {
        final var exception = new PositionClusteringException();

        assertInstanceOf(NavigationException.class, exception);
        assertNull(exception.getMessage());
        assertNull(exception.getCause());
    }

    /**
     * The message is kept.
     */
    @Test
    void constructor_whenMessage_keepsMessage() {
        final var exception = new PositionClusteringException(MESSAGE);

        assertEquals(MESSAGE, exception.getMessage());
        assertNull(exception.getCause());
    }

    /**
     * The message and the cause are kept.
     */
    @Test
    void constructor_whenMessageAndCause_keepsBoth() {
        final var cause = new IllegalStateException();

        final var exception = new PositionClusteringException(MESSAGE, cause);

        assertEquals(MESSAGE, exception.getMessage());
        assertSame(cause, exception.getCause());
    }

    /**
     * The cause is kept.
     */
    @Test
    void constructor_whenCause_keepsCause() {
        final var cause = new IllegalStateException();

        final var exception = new PositionClusteringException(cause);

        assertSame(cause, exception.getCause());
    }
}
