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

/**
 * A position and its weight, as consumed by the averaging and clustering classes of this library.
 *
 * <p>
 * This is a plain holder: it neither copies the position nor validates its values, which is done by whoever consumes
 * it. A source of weighted positions may therefore reuse one {@link NEDPosition} instance, changing it for every
 * element. To allow this, consumers read the values at once and do not keep a reference to the position.
 *
 * @param position position, with latitude and longitude expressed in radians and height in meters.
 * @param weight   weight of the position. Only the ratios between weights matter.
 */
public record WeightedPosition(NEDPosition position, double weight) {
}
