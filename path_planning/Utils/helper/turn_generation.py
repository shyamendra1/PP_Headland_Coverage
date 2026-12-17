from .geodesy import Geodesy

from math import atan2, radians, cos, sin, asin, sqrt , degrees, acos, pi, tan
import numpy as np

class GenerateTurn:

    def __init__(self):
        self.geo = Geodesy() 


    def flatturn(self, gcp_1, gcp_2, turning_radius,way,track_bearing=None):
        bear = self.geo.angle(gcp_1, gcp_2)[0]
        if track_bearing is None:
            track_bearing = bear

        endpoint_bearing = self.geo.angle(gcp_1, gcp_2)[0]

        side_sign = sin(radians(endpoint_bearing - track_bearing))
        side = 1 if side_sign >= 0 else -1
        center_bearing = track_bearing + side * 90

        def radius_arc(center, radius, start, end, direction):
            start_angle = self.geo.angle(center, start)[0]
            end_angle = self.geo.angle(center, end)[0]
            
            if direction > 0:
                angle_delta = (end_angle - start_angle) % 360
            else:
                angle_delta = -((start_angle - end_angle) % 360)

            steps = max(4, int(abs(angle_delta) / 5) + 1)
            points = [start]
            for index in range(1, steps):
                angle = start_angle + angle_delta * index / steps
                points.append(self.geo.points(center, radius, angle))
            points.append(end)
            return points

        # The two tangent-circle centers face each other: F is offset from A
        # toward the next track and G is offset from C in the opposite way.
        c1 = self.geo.points(gcp_1, turning_radius, center_bearing)
        c2 = self.geo.points(gcp_2, turning_radius, center_bearing + 180)
        # For equal-radius circles, the external common tangent is parallel
        # to the line joining their centers. H and I are the two tangent
        # points on that line, so the middle segment is perpendicular to both
        # radii instead of forming a kink at either arc.
        center_line = self.geo.angle(c1, c2)[0]
        tangent_candidates = []
        for offset in (90, -90):
            radius_bearing = center_line + offset
            H_candidate = self.geo.points(c1, turning_radius, radius_bearing)
            I_candidate = self.geo.points(c2, turning_radius, radius_bearing)
            tangent_candidates.append((H_candidate, I_candidate, radius_bearing))

        def bearing_error(actual, expected):
            return abs((actual - expected + 180) % 360 - 180)

        tangent_scores = []
        for H_candidate, I_candidate, radius_bearing in tangent_candidates:
            middle_bearing = self.geo.angle(H_candidate, I_candidate)[0]
            arc_tangent = radius_bearing + side * 90
            tangent_scores.append(bearing_error(middle_bearing, arc_tangent))

        
        H, I, _ = tangent_candidates[0 if tangent_scores[0] <= tangent_scores[1] else 1]

        entry_arc = radius_arc(c1, turning_radius, gcp_1, H, side)
        exit_arc = radius_arc(c2, turning_radius, I, gcp_2, side)
        points = entry_arc + [I] + exit_arc[1:]

        if way == 1:
            return points
        return list(reversed(points))