"""Suitability score for choosing which flower to approach.

Each term is in [0, 1]; the score is their weighted mean, and a flower is eligible
only if its stage is in ``eligible_stages``.
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class SelectionWeights:
    quality: float = 1.0        # pose estimate quality
    confidence: float = 1.0     # detector confidence
    distance: float = 1.0       # closer to the tool / robot is better
    facing: float = 1.0         # blossom facing the robot is easier to approach
    clearance: float = 1.0      # nothing inside the approach cylinder
    reachable: float = 2.0      # IK solution for the standoff pose


def suitability(quality, confidence, distance, facing_cos, blocking_points, reachable,
                weights=None, distance_scale=0.6, blocking_scale=15.0):
    """reachable: True, False or None (unknown, scored 0.5)."""
    w = weights or SelectionWeights()
    terms = {
        "quality": float(np.clip(quality, 0, 1)),
        "confidence": float(np.clip(confidence, 0, 1)),
        "distance": float(np.exp(-max(distance, 0.0) / distance_scale)),
        "facing": float(np.clip((facing_cos + 1.0) / 2.0, 0, 1)),
        "clearance": float(np.exp(-max(blocking_points, 0) / blocking_scale)),
        "reachable": 0.5 if reachable is None else float(bool(reachable)),
    }
    total = sum(getattr(w, k) for k in terms)
    score = sum(getattr(w, k) * v for k, v in terms.items()) / total
    if reachable is False:
        score *= 0.3
    return score, terms
