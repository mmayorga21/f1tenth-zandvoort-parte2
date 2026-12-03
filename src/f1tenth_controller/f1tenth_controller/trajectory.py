"""Distance-bounded trajectory geometry, independent of ROS and driving."""
from bisect import bisect_left, bisect_right
from collections import deque
import math


class Trajectory:
    def __init__(self, max_length_m, spacing_m=.15):
        if not all(math.isfinite(v) and v > 0.0 for v in (max_length_m, spacing_m)):
            raise ValueError('Trail length and sample spacing must be positive and finite')
        self.max_length = max_length_m
        self.spacing = spacing_m
        self.clear()

    def clear(self):
        self.points = deque()
        self.distance = 0.0
        self.previous = None

    def add(self, x, y):
        if not all(math.isfinite(v) for v in (x, y)):
            return
        if self.previous is None:
            self.previous = (x, y)
            self.points.append((0.0, x, y))
            return
        step = math.dist(self.previous, (x, y))
        self.previous = (x, y)
        if step < 1e-8:
            return
        self.distance += step
        if self.distance-self.points[-1][0] >= self.spacing:
            self.points.append((self.distance, x, y))
        cutoff = self.distance-self.max_length
        # Keep one point before the cutoff to interpolate the exact tail.
        while len(self.points) > 1 and self.points[1][0] <= cutoff:
            self.points.popleft()

    def bands(self, count=16):
        """Return line strips with a uniform alpha per distance-age band.

        Marker per-vertex alpha is unsupported in Humble. Separate strips
        therefore fade the oldest quarter without relying on point colours.
        """
        if len(self.points) == 0 or self.distance <= 0.0:
            return []
        points = list(self.points)
        if self.distance > points[-1][0]:
            points.append((self.distance, *self.previous))
        distances = [p[0] for p in points]

        def interpolate(distance):
            index = bisect_left(distances, distance)
            if index == 0:
                return points[0][1:]
            if index == len(points):
                return points[-1][1:]
            a, b = points[index-1], points[index]
            fraction = (distance-a[0])/(b[0]-a[0])
            return (a[1]+fraction*(b[1]-a[1]), a[2]+fraction*(b[2]-a[2]))

        strips = []
        for index in range(count):
            lower = max(0.0, self.distance-(index+1)*self.max_length/count)
            upper = self.distance-index*self.max_length/count
            if upper-lower <= 1e-8:
                continue
            inside = points[bisect_right(distances, lower):bisect_left(distances, upper)]
            line = [interpolate(lower)]+[p[1:] for p in inside]+[interpolate(upper)]
            age_fraction = (index+.5)/count
            alpha = .9*min(1.0, (1.0-age_fraction)/.25)
            strips.append((index, alpha, line))
        return strips
