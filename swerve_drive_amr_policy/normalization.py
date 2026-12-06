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

"""Observation normalization utilities."""

from dataclasses import dataclass
from pathlib import Path
import pickle

import numpy as np

OBSERVATION_SIZE = 51


@dataclass(frozen=True)
class ObservationNormalizer:
    """Observation normalization parameters."""

    mean: np.ndarray
    variance: np.ndarray
    epsilon: float
    clip_observation: float

    def __post_init__(self):
        mean = np.asarray(self.mean, dtype=np.float64)
        variance = np.asarray(self.variance, dtype=np.float64)

        if mean.shape != (OBSERVATION_SIZE,):
            raise ValueError("Normalization mean must have " "shape (51,)")

        if variance.shape != (OBSERVATION_SIZE,):
            raise ValueError("Normalization variance must have " "shape (51,)")

        if not np.all(np.isfinite(mean)):
            raise ValueError("Normalization mean must be finite")

        if not np.all(np.isfinite(variance)):
            raise ValueError("Normalization variance must be finite")

        if np.any(variance < 0.0):
            raise ValueError("Normalization variance must be " "non-negative")

        epsilon = float(self.epsilon)
        clip_observation = float(self.clip_observation)

        if not np.isfinite(epsilon) or epsilon <= 0.0:
            raise ValueError("Normalization epsilon must be " "positive and finite")

        if not np.isfinite(clip_observation) or clip_observation <= 0.0:
            raise ValueError("Observation clip must be positive " "and finite")

        object.__setattr__(self, "mean", mean.copy())
        object.__setattr__(self, "variance", variance.copy())
        object.__setattr__(self, "epsilon", epsilon)
        object.__setattr__(self, "clip_observation", clip_observation)

    def normalize(self, observation):
        """Normalize one raw 51-value observation."""
        raw = np.asarray(observation, dtype=np.float32)

        if raw.shape != (OBSERVATION_SIZE,):
            raise ValueError("Observation must have shape (51,)")

        if not np.all(np.isfinite(raw)):
            raise ValueError("Observation must be finite")

        normalized = np.clip(
            (raw.astype(np.float64) - self.mean)
            / np.sqrt(self.variance + self.epsilon),
            -self.clip_observation,
            self.clip_observation,
        ).astype(np.float32)

        if normalized.shape != (OBSERVATION_SIZE,):
            raise RuntimeError("Normalized observation shape " "must be (51,)")

        if not np.all(np.isfinite(normalized)):
            raise RuntimeError("Normalized observation is not finite")

        return normalized


def load_observation_normalizer(path):
    """Load observation normalization parameters."""
    normalization_path = Path(path).resolve()

    if not normalization_path.is_file():
        raise FileNotFoundError(
            "Normalization file is missing: " f"{normalization_path}"
        )

    with normalization_path.open("rb") as stream:
        saved = pickle.load(stream)

    obs_rms = getattr(saved, "obs_rms", None)

    if obs_rms is None:
        raise ValueError("Saved normalization has no " "observation statistics")

    if not bool(getattr(saved, "norm_obs", False)):
        raise ValueError("Saved normalization does not " "normalize observations")

    return ObservationNormalizer(
        mean=obs_rms.mean,
        variance=obs_rms.var,
        epsilon=getattr(saved, "epsilon", None),
        clip_observation=getattr(saved, "clip_obs", None),
    )
