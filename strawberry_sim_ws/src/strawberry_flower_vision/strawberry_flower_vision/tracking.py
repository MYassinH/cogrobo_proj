"""Flower tracks with stable IDs, kept in a fixed frame (e.g. ``world``).

The flowers are static in this world, so a track is a running estimate of a fixed
3D point and direction: new observations are blended in with exponential smoothing,
weighted by pose quality. Tracks persist while out of view (a flower map for the
operator) and are removed only when they should be visible but are repeatedly
missed.
"""

import itertools
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Observation:
    position: np.ndarray        # fixed frame
    normal: np.ndarray          # fixed frame, unit
    diameter: float
    confidence: float
    quality: float
    label: str = "open"
    extra: dict = field(default_factory=dict)


@dataclass
class Track:
    id: int
    position: np.ndarray
    normal: np.ndarray
    diameter: float
    confidence: float
    quality: float
    label: str
    first_stamp: float
    last_stamp: float
    hits: int = 1
    misses: int = 0             # consecutive frames expected-visible but not matched
    position_var: float = 0.0   # running variance of the position (m^2), for display
    last_observation: Observation = None

    @property
    def age(self):
        return self.last_stamp - self.first_stamp


class FlowerTracker:
    def __init__(self, match_distance=0.04, smoothing=0.3, min_hits=3,
                 max_misses=8, tentative_max_misses=2, normal_smoothing=0.3):
        self.match_distance = match_distance
        self.smoothing = smoothing
        self.normal_smoothing = normal_smoothing
        self.min_hits = min_hits
        self.max_misses = max_misses
        self.tentative_max_misses = tentative_max_misses
        self.tracks = {}
        self._ids = itertools.count(1)

    def confirmed(self):
        return [t for t in self.tracks.values() if t.hits >= self.min_hits]

    def update(self, observations, stamp, expected_visible=None):
        """Associate, update, create and prune.

        expected_visible: optional callable(position) -> bool telling whether a track
        should appear in the current image (inside the view, not occluded). Without
        it, only tentative tracks are pruned.
        Returns the list of (track, observation) pairs matched this frame.
        """
        pairs = self._associate(observations)
        matched_tracks = set()
        matched_obs = set()
        result = []
        for ti, oi in pairs:
            track = self.tracks[ti]
            obs = observations[oi]
            self._blend(track, obs, stamp)
            matched_tracks.add(ti)
            matched_obs.add(oi)
            result.append((track, obs))

        for ti, track in list(self.tracks.items()):
            if ti in matched_tracks:
                continue
            tentative = track.hits < self.min_hits
            if tentative:
                should_see = True  # unconfirmed tracks must be re-seen in the next frames
            else:
                should_see = bool(expected_visible(track.position)) if expected_visible else False
            if should_see:
                track.misses += 1
            limit = self.tentative_max_misses if tentative else self.max_misses
            if track.misses > limit:
                del self.tracks[ti]

        for oi, obs in enumerate(observations):
            if oi in matched_obs:
                continue
            track = Track(id=next(self._ids), position=obs.position.copy(),
                          normal=obs.normal / np.linalg.norm(obs.normal), diameter=obs.diameter,
                          confidence=obs.confidence, quality=obs.quality, label=obs.label,
                          first_stamp=stamp, last_stamp=stamp, last_observation=obs)
            self.tracks[track.id] = track
            result.append((track, obs))
        return result

    def _associate(self, observations):
        """Greedy nearest-neighbour matching within the distance gate."""
        if not self.tracks or not observations:
            return []
        ids = list(self.tracks)
        track_pos = np.array([self.tracks[i].position for i in ids])
        obs_pos = np.array([o.position for o in observations])
        dist = np.linalg.norm(track_pos[:, None, :] - obs_pos[None, :, :], axis=2)
        pairs = []
        used_t, used_o = set(), set()
        for flat in np.argsort(dist, axis=None):
            ti, oi = np.unravel_index(flat, dist.shape)
            if dist[ti, oi] > self.match_distance:
                break
            if ti in used_t or oi in used_o:
                continue
            used_t.add(ti)
            used_o.add(oi)
            pairs.append((ids[ti], int(oi)))
        return pairs

    def _blend(self, track, obs, stamp):
        weight = self.smoothing * (0.5 + 0.5 * obs.quality)
        delta = obs.position - track.position
        track.position = track.position + weight * delta
        track.position_var = (1 - weight) * (track.position_var + weight * float(delta @ delta))
        normal = obs.normal / np.linalg.norm(obs.normal)
        if np.dot(normal, track.normal) < 0:
            # A flipped estimate (seen from behind) should not cancel the track's normal.
            normal = -normal
        w_n = self.normal_smoothing * (0.5 + 0.5 * obs.quality)
        blended = (1 - w_n) * track.normal + w_n * normal
        track.normal = blended / np.linalg.norm(blended)
        track.diameter = (1 - weight) * track.diameter + weight * obs.diameter
        track.confidence = max(obs.confidence, (1 - weight) * track.confidence + weight * obs.confidence)
        track.quality = (1 - weight) * track.quality + weight * obs.quality
        track.label = obs.label
        track.hits += 1
        track.misses = 0
        track.last_stamp = stamp
        track.last_observation = obs
