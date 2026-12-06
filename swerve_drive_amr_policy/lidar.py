# Copyright 2026 Mezael Docoy
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""LiDAR scan sectorization utilities."""

import numpy as np

SECTOR_COUNT = 36
MAXIMUM_OBSTACLE_DISTANCE = 10.0
FULL_ROTATION = 2.0 * np.pi
SECTOR_WIDTH = FULL_ROTATION / SECTOR_COUNT


def _finite_scalar(name, value):
    result = float(value)

    if not np.isfinite(result):
        raise ValueError(f"{name} must be finite")

    return result


def sectorize_lidar_scan(
    ranges, angle_min, angle_increment, range_min=0.0, range_max=np.inf
):
    """
    Return 36 nearest valid scan distances in robot-frame order.

    Sector zero begins at -pi radians. Subsequent sectors proceed
    counterclockwise in ten-degree increments. Invalid samples are
    ignored. A sector without a valid sample is represented by the
    policy maximum distance of 10 meters.
    """
    scan = np.asarray(ranges, dtype=np.float64)

    if scan.ndim != 1:
        raise ValueError("ranges must be one-dimensional")

    if scan.size == 0:
        raise ValueError("ranges must not be empty")

    minimum_angle = _finite_scalar("angle_min", angle_min)
    increment = _finite_scalar("angle_increment", angle_increment)
    minimum_range = _finite_scalar("range_min", range_min)

    maximum_range = float(range_max)

    if increment <= 0.0:
        raise ValueError("angle_increment must be greater " "than zero")

    if minimum_range < 0.0:
        raise ValueError("range_min must be non-negative")

    if np.isnan(maximum_range):
        raise ValueError("range_max must not be NaN")

    if maximum_range <= minimum_range:
        raise ValueError("range_max must be greater than " "range_min")

    sample_angles = minimum_angle + np.arange(scan.size, dtype=np.float64) * increment

    wrapped_angles = (sample_angles + np.pi) % FULL_ROTATION - np.pi

    sector_indices = np.floor((wrapped_angles + np.pi) / SECTOR_WIDTH).astype(np.int64)

    sector_indices = np.clip(sector_indices, 0, SECTOR_COUNT - 1)

    valid = np.isfinite(scan) & (scan >= minimum_range) & (scan <= maximum_range)

    sectors = np.full(SECTOR_COUNT, MAXIMUM_OBSTACLE_DISTANCE, dtype=np.float64)

    valid_indices = sector_indices[valid]
    valid_ranges = np.clip(scan[valid], 0.0, MAXIMUM_OBSTACLE_DISTANCE)

    np.minimum.at(sectors, valid_indices, valid_ranges)

    result = sectors.astype(np.float32)

    if result.shape != (SECTOR_COUNT,):
        raise RuntimeError("LiDAR sector contract was violated")

    if not np.all(np.isfinite(result)):
        raise RuntimeError("LiDAR sectors contain nonfinite " "values")

    if np.any(result < 0.0) or np.any(result > MAXIMUM_OBSTACLE_DISTANCE):
        raise RuntimeError("LiDAR sectors are outside the " "policy range")

    return result
