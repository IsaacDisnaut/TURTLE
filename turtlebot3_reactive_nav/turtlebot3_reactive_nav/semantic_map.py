"""Semantic object map: remember what each obstacle was and where, in the map frame.

Pure Python, no ROS, so it can be unit tested.

  observe()  a labelled obstacle (from the camera/LiDAR fusion) at map (x, y):
             merged into the nearest stored object within merge_radius, else a new object.
             Position = running average, label = score-weighted vote over all sightings.
             An object is 'confirmed' after min_observations camera sightings, so a single
             wrong YOLO frame never reaches the map.
  check()    the LiDAR looked at a stored object's position:
               seen_through=True  -> the beam went past it: nothing there now (miss)
               seen_through=False -> something is still there (misses reset)
             After max_misses misses in a row the object is removed (it was moved away).
  expire()   moving classes (person, dog, ...) are dropped dynamic_ttl s after their last
             sighting; tentative objects that never got confirmed are dropped after
             tentative_ttl s.
"""

from dataclasses import dataclass, field
import math


@dataclass
class SemanticObject:
    id: int
    x: float
    y: float
    size: float
    votes: dict = field(default_factory=dict)      # label -> summed score
    n_obs: int = 0                                  # camera sightings
    first_seen: float = 0.0
    last_seen: float = 0.0
    misses: int = 0

    @property
    def label(self):
        return max(self.votes, key=self.votes.get) if self.votes else 'unknown'

    @property
    def confidence(self):
        """Share of the votes that agree with the winning label (0..1)."""
        total = sum(self.votes.values())
        return self.votes[self.label] / total if total > 0 else 0.0

    def to_dict(self):
        return {'id': self.id, 'label': self.label, 'confidence': round(self.confidence, 3),
                'x': round(self.x, 3), 'y': round(self.y, 3), 'size': round(self.size, 3),
                'observations': self.n_obs, 'first_seen': round(self.first_seen, 3),
                'last_seen': round(self.last_seen, 3),
                'votes': {k: round(v, 3) for k, v in self.votes.items()}}

    @classmethod
    def from_dict(cls, d):
        return cls(id=int(d['id']), x=float(d['x']), y=float(d['y']),
                   size=float(d.get('size', 0.1)),
                   votes={k: float(v) for k, v in d.get('votes', {d['label']: 1.0}).items()},
                   n_obs=int(d.get('observations', 1)),
                   first_seen=float(d.get('first_seen', 0.0)),
                   last_seen=float(d.get('last_seen', 0.0)))


class SemanticMap:
    def __init__(self, merge_radius=0.35, min_observations=3, max_misses=15,
                 dynamic_classes=('person', 'dog', 'cat', 'bicycle'), dynamic_ttl=2.0,
                 tentative_ttl=5.0, position_alpha=0.3,
                 ignore_labels=('wall', 'unknown')):
        self.merge_radius = merge_radius
        self.min_observations = min_observations
        self.max_misses = max_misses
        self.dynamic_classes = set(dynamic_classes)
        self.dynamic_ttl = dynamic_ttl
        self.tentative_ttl = tentative_ttl
        self.alpha = position_alpha
        self.ignore_labels = set(ignore_labels)
        self.objects = {}
        self._next_id = 1

    # ----------------------------------------------------------------- queries
    def is_confirmed(self, obj):
        return obj.n_obs >= self.min_observations

    def confirmed(self):
        return [o for o in self.objects.values() if self.is_confirmed(o)]

    def nearest(self, x, y, radius=None):
        radius = self.merge_radius if radius is None else radius
        best, best_d = None, radius
        for o in self.objects.values():
            d = math.hypot(o.x - x, o.y - y)
            if d <= best_d:
                best, best_d = o, d
        return best

    # ----------------------------------------------------------------- updates
    def observe(self, label, score, x, y, size, now):
        """Add one labelled sighting. Returns the object it went to, or None if ignored."""
        if label in self.ignore_labels:
            return None
        score = max(float(score), 0.05)            # every camera sighting counts a little
        obj = self.nearest(x, y, max(self.merge_radius, 0.0))
        if obj is None:
            obj = SemanticObject(id=self._next_id, x=x, y=y, size=size, first_seen=now)
            self._next_id += 1
            self.objects[obj.id] = obj
        else:
            a = self.alpha
            obj.x += a * (x - obj.x)
            obj.y += a * (y - obj.y)
            obj.size += a * (size - obj.size)
        obj.votes[label] = obj.votes.get(label, 0.0) + score
        obj.n_obs += 1
        obj.last_seen = now
        obj.misses = 0
        return obj

    def check(self, obj_id, seen_through):
        """LiDAR evidence at a stored object. Returns True if the object was removed."""
        obj = self.objects.get(obj_id)
        if obj is None:
            return False
        if seen_through:
            obj.misses += 1
            if obj.misses >= self.max_misses:
                del self.objects[obj_id]
                return True
        else:
            obj.misses = 0
        return False

    def expire(self, now):
        """Drop moving classes and unconfirmed objects that were not seen recently."""
        removed = []
        for oid, o in list(self.objects.items()):
            age = now - o.last_seen
            if (o.label in self.dynamic_classes and age > self.dynamic_ttl) or \
                    (not self.is_confirmed(o) and age > self.tentative_ttl):
                removed.append(oid)
                del self.objects[oid]
        return removed

    def clear(self):
        self.objects.clear()

    # ------------------------------------------------------------- save / load
    def to_list(self, confirmed_only=True):
        objs = self.confirmed() if confirmed_only else self.objects.values()
        return [o.to_dict() for o in sorted(objs, key=lambda o: o.id)]

    def load(self, items):
        for d in items:
            o = SemanticObject.from_dict(d)
            self._next_id = max(self._next_id, o.id + 1)     # never reuse a saved id
            if o.label in self.dynamic_classes:
                continue                              # people from an old session are gone
            o.n_obs = max(o.n_obs, self.min_observations)
            self.objects[o.id] = o
            self._next_id = max(self._next_id, o.id + 1)


# --------------------------------------------------------------- Nav2 keepout mask
def parse_class_values(items):
    """['person:0.4', 'dog:0.3'] -> {'person': 0.4, 'dog': 0.3} (ROS has no dict params)."""
    out = {}
    for item in items or []:
        name, _, value = str(item).rpartition(':')
        if name:
            out[name.strip()] = float(value)
    return out


def rasterize_mask(zones, resolution=0.05, falloff=0.3, falloff_max=60, grid=None):
    """Draw keep-out zones into an OccupancyGrid-style mask for nav2 KeepoutFilter.

    zones: [(x, y, lethal_radius)] in the map frame. Inside lethal_radius the mask is 100
    (-> cost 254, the robot centre must not go there), then it falls linearly from
    falloff_max to 1 over `falloff` metres (the planner keeps extra distance), 0 elsewhere
    (0 never lowers a cost: KeepoutFilter only raises costs).

    grid: (origin_x, origin_y, width, height) to draw into, normally the occupancy map's.
      Use it: Jazzy's KeepoutFilter refreshes costmap cells (0, 0)..(mask width, height)
      counted from the COSTMAP origin when a new mask arrives, so the mask must start at
      the map origin. Without grid, a grid just around the zones is used.
    Returns (origin_x, origin_y, width, height, data: int8 row-major, row 0 = lowest y).
    """
    import numpy as np
    if grid is None:
        if not zones:
            return 0.0, 0.0, 1, 1, np.zeros(1, dtype=np.int8)
        reach = max(r for _, _, r in zones) + falloff + resolution
        xs = [x for x, _, _ in zones]
        ys = [y for _, y, _ in zones]
        ox = math.floor((min(xs) - reach) / resolution) * resolution
        oy = math.floor((min(ys) - reach) / resolution) * resolution
        w = int(math.ceil((max(xs) + reach - ox) / resolution))
        h = int(math.ceil((max(ys) + reach - oy) / resolution))
    else:
        ox, oy, w, h = grid
    mask = np.zeros((h, w), dtype=float)
    for x, y, r in zones:
        # only the cells this zone can reach
        reach = r + falloff + resolution
        i0 = max(0, int((x - reach - ox) / resolution))
        i1 = min(w, int(math.ceil((x + reach - ox) / resolution)))
        j0 = max(0, int((y - reach - oy) / resolution))
        j1 = min(h, int(math.ceil((y + reach - oy) / resolution)))
        if i0 >= i1 or j0 >= j1:
            continue                                    # zone outside the grid
        gx, gy = np.meshgrid(ox + (np.arange(i0, i1) + 0.5) * resolution,
                             oy + (np.arange(j0, j1) + 0.5) * resolution)
        d = np.hypot(gx - x, gy - y)
        val = np.where(d <= r, 100.0, 0.0)
        if falloff > 0:
            band = (d > r) & (d <= r + falloff)
            val = np.where(band, np.maximum(1.0, falloff_max * (1 - (d - r) / falloff)), val)
        mask[j0:j1, i0:i1] = np.maximum(mask[j0:j1, i0:i1], val)
    return ox, oy, w, h, np.round(mask).astype(np.int8).ravel()
