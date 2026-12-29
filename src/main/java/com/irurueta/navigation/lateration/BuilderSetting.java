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
package com.irurueta.navigation.lateration;

import com.irurueta.navigation.LockedException;

/**
 * Deferred call to a setter, stored by a builder until the instance to be built exists.
 *
 * @param <S> type of the instance being built.
 */
@FunctionalInterface
interface BuilderSetting<S> {

    /**
     * Calls the setter on the provided instance.
     *
     * @param instance instance being built.
     * @throws LockedException if instance is locked, which cannot happen on a new instance.
     */
    void applyTo(S instance) throws LockedException;
}
