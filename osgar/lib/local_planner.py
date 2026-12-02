import math
import numpy as np
import cProfile


g_pr = cProfile.Profile()
g_count = 0


def normalize_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class LocalPlannerRef:
    def __init__(self, scan_start=math.radians(-135), scan_end=math.radians(135), direction_adherence=math.radians(90),
                 max_obstacle_distance=1.5, obstacle_influence=1.2, scan_subsample=1, max_considered_obstacles=None):
        self.last_scan = None
        self.scan_start = scan_start
        self.scan_end = scan_end
        self.direction_adherence = direction_adherence
        self.max_obstacle_distance = max_obstacle_distance
        self.obstacle_influence = obstacle_influence
        self.scan_subsample = scan_subsample

    def update(self, scan):
        self.last_scan = scan[::self.scan_subsample] if self.scan_subsample > 1 else scan

    def recommend(self, desired_dir):
        if self.last_scan is None:
            return 1.0, desired_dir

        obstacles = []
        for (i, measurement) in enumerate(self.last_scan):
            if measurement == 0:
                continue
            if measurement * 1e-3 > self.max_obstacle_distance:
                continue
            measurement_angle = self.scan_start + (self.scan_end - self.scan_start) * i / float(len(self.last_scan) - 1)
            measurement_vector = math.cos(measurement_angle), math.sin(measurement_angle)

            # Converting from millimeters to meters.
            obstacle_xy = [mv * (measurement * 1e-3) for mv in measurement_vector]

            obstacles.append(obstacle_xy)

        if not obstacles:
            return 1.0, normalize_angle(desired_dir)

        # Best direction points roughly in desired_dir and does not come too close to any obstacle.
        def is_desired(direction):
            direction_delta = normalize_angle(direction - desired_dir)
            return math.exp(-(direction_delta / self.direction_adherence)**2)  # Fuzzy equality

        def is_risky(direction):
            direction_vector = math.cos(direction), math.sin(direction)
            riskiness = 0.
            for obstacle_xy in obstacles:
                # Obstacles behind the robot from the perspective of the desired direction do not matter.
                # The formula below computes cos(angle between the two vectors) * their_norms. Norms are positive, so a negative result implies abs(angle) > 90deg.
                if sum(d * o for (d, o) in zip(direction_vector, obstacle_xy)) < 0:
                    continue

                # Distance between the obstacle and line defined by direction.
                # https://en.wikipedia.org/wiki/Distance_from_a_point_to_a_line
                # Norm of direction_vector is 1.0, so we do not need to divide by it.
                off_track_distance = abs(direction_vector[1] * obstacle_xy[0] - direction_vector[0] * obstacle_xy[1])

                r = math.exp(-(off_track_distance / self.obstacle_influence)**2)
                if r > riskiness: # max as fuzzy OR.
                    riskiness = r

            return riskiness

        def is_safe(direction):
            return 1.0 - is_risky(direction)  # Fuzzy negation.

        def is_good(direction):
            return min(is_safe(direction), is_desired(direction))  # Fuzzy AND.

        return max((is_good(math.radians(direction)), math.radians(direction)) for direction in range(-180, 180, 3))


class LocalPlannerOpt:
    """
    Optimized version of Local Planner.
    1) ignore all directions into obstacles - there is always a way out (lidar is 270 degrees so it can go freely back)
       and way into the obstacle will have high penalization cost.
    2) leave complex evaluation as the last step for already best direction
    """
    def __init__(self, scan_start=math.radians(-135), scan_end=math.radians(135), direction_adherence=math.radians(90),
                 max_obstacle_distance=1.5, obstacle_influence=1.2, scan_subsample=1, max_considered_obstacles=None):
        self.last_scan = None
        self.scan_start = scan_start
        self.scan_end = scan_end
        self.direction_adherence = direction_adherence
        self.max_obstacle_distance = max_obstacle_distance
        self.obstacle_influence = obstacle_influence
        self.scan_subsample = scan_subsample

    def update(self, scan):
        self.last_scan = scan[::self.scan_subsample] if self.scan_subsample > 1 else scan

    def recommend(self, desired_dir):
        if self.last_scan is None:
            return 1.0, desired_dir

        # valid candidate angles for consideration
        valid = [True] * 361  # indexed -180 .. 180

        obstacles = []
        for (i, measurement) in enumerate(self.last_scan):
            if measurement == 0:
                continue
            if measurement * 1e-3 > self.max_obstacle_distance:
                continue
            measurement_angle = self.scan_start + (self.scan_end - self.scan_start) * i / float(len(self.last_scan) - 1)
            measurement_vector = math.cos(measurement_angle), math.sin(measurement_angle)

            # Converting from millimeters to meters.
            obstacle_xy = [mv * measurement * 1e-3 for mv in measurement_vector]

            obstacles.append(obstacle_xy)
            valid[int(math.degrees(normalize_angle(measurement_angle))) + 180] = False

#        print('obstacles', len(obstacles))
        if not obstacles:
            return 1.0, normalize_angle(desired_dir)

        # Best direction points roughly in desired_dir and does not come too close to any obstacle.
        def is_desired(direction):
            direction_delta = normalize_angle(direction - desired_dir)
            return math.exp(-(direction_delta / self.direction_adherence)**2)  # Fuzzy equality

        def is_risky(direction):
            direction_vector = math.cos(direction), math.sin(direction)
            min_off_track_distance = 1000.
            for obstacle_xy in obstacles:
                # Obstacles behind the robot from the perspective of the desired direction do not matter.
                # The formula below computes cos(angle between the two vectors) * their_norms. Norms are positive, so a negative result implies abs(angle) > 90deg.
                if sum(d * o for (d, o) in zip(direction_vector, obstacle_xy)) < 0:
                    continue

                # Distance between the obstacle and line defined by direction.
                # https://en.wikipedia.org/wiki/Distance_from_a_point_to_a_line
                # Norm of direction_vector is 1.0, so we do not need to divide by it.
                off_track_distance = abs(direction_vector[1] * obstacle_xy[0] - direction_vector[0] * obstacle_xy[1])

                if off_track_distance < min_off_track_distance: # max as fuzzy OR.
                    min_off_track_distance = off_track_distance

            riskiness = math.exp(-(min_off_track_distance / self.obstacle_influence)**2)
            return riskiness

        def is_safe(direction):
            return 1.0 - is_risky(direction)  # Fuzzy negation.

        def is_good(direction):
            return min(is_safe(direction), is_desired(direction))  # Fuzzy AND.

        return max((is_good(math.radians(direction)), math.radians(direction)) for direction in range(-180, 180, 3) if valid[direction + 180])

class LocalPlannerNumpy:
    def __init__(self, scan_start=math.radians(-135), scan_end=math.radians(135), direction_adherence=math.radians(90),
                 max_obstacle_distance=1.5, obstacle_influence=1.2, scan_subsample=1, max_considered_obstacles=None):
        self.last_scan = None
        self.scan_start = scan_start
        self.scan_end = scan_end
        self.direction_adherence = direction_adherence
        self.max_obstacle_distance = max_obstacle_distance
        self.obstacle_influence = obstacle_influence

        self.considered_directions = np.radians(
                np.linspace(
                    -180, +180, 360//3, endpoint=False)).reshape((-1, 1))
        self.considered_directions_cos = np.cos(self.considered_directions)
        self.considered_directions_sin = np.sin(self.considered_directions)
        self.scan_subsample = scan_subsample

        # To be filled in later, once we know how many directions per scan we
        # receive.
        self.angles = None
        self.angles_cos = None
        self.angles_sin = None
        self.scan = None
        self.points = None  # obstacles (x, y) in meters, set by update_gridmap
        self.max_considered_obstacles = max_considered_obstacles

    def update(self, scan):
        self.points = None
        self.scan = np.asarray(scan[::self.scan_subsample] if self.scan_subsample > 1 else scan) * 1e-3

        if self.angles is None or len(self.scan) != self.angles.shape[1]:
            n = len(self.scan)
            delta = (self.scan_end - self.scan_start) / (n - 1)
            self.angles = np.linspace(
                    self.scan_start,
                    self.scan_end,
                    n).reshape((1, -1))
            self.angles_cos = np.cos(self.angles)
            self.angles_sin = np.sin(self.angles)

    def update_gridmap(self, gridmap, resolution, yaw=0.0):
        """Use a local map (osgar.proc.local_map) instead of a scan.
        gridmap: n x n, 1 = obstacle (other values are ignored), the robot is in the cell [n//2][n//2],
        axes are aligned with the world, resolution in meters per cell, yaw (rad) = heading of the robot in the world.
        The obstacles are rotated to the robot frame, so recommend() works in the robot frame as usual."""
        grid = np.asarray(gridmap)
        half = grid.shape[0] // 2
        i, j = np.nonzero(grid == 1)
        wx = (i - half) * resolution
        wy = (j - half) * resolution
        c, s = math.cos(yaw), math.sin(yaw)
        x = c * wx + s * wy
        y = -s * wx + c * wy
        near = np.hypot(x, y) <= self.max_obstacle_distance
        self.scan = None
        self.points = (x[near], y[near])

    def recommend(self, desired_dir):
        if self.points is not None:
            x, y = self.points
        elif self.scan is None:
            return 0.0, desired_dir
        else:
            x, y = self._scan_to_points()
        return self._recommend_points(x, y, desired_dir)

    def _scan_to_points(self):
        NO_MEASUREMENT = 0
        is_valid = np.logical_and(
                self.scan != NO_MEASUREMENT,
                self.scan <= self.max_obstacle_distance)
        valid_scan = self.scan[is_valid]
        is_valid = is_valid.reshape((1, -1))
        return self.angles_cos[is_valid] * valid_scan, self.angles_sin[is_valid] * valid_scan

    def _recommend_points(self, x, y, desired_dir):
        if x.shape[0] == 0:
            return 1.0, normalize_angle(desired_dir)

        if self.max_considered_obstacles is not None and x.shape[0] > self.max_considered_obstacles:
            nth = math.ceil(x.shape[0] / self.max_considered_obstacles)
            x = x[::nth]
            y = y[::nth]

        num_considered_directions = self.considered_directions.shape[0]
        xs = np.broadcast_to(x, (num_considered_directions, x.shape[0]))
        ys = np.broadcast_to(y, (num_considered_directions, y.shape[0]))
        dist_from_line = np.abs(xs * self.considered_directions_sin -
                                ys * self.considered_directions_cos)
        # Obstacles behind the robot from the perspective of the desired direction do not matter.
        # The formula below computes cos(angle between the two vectors) * their_norms. Norms are positive, so a negative result implies abs(angle) > 90deg.
        is_in_front = (xs * self.considered_directions_cos +
                       ys * self.considered_directions_sin) >= 0
        # Only valid points that can block the movement count.
        dist_from_line = np.where(is_in_front, dist_from_line, float('inf'))
        # In each direction, we only care about the nearest obstacle.
        min_dist = np.min(dist_from_line, axis=1)
        risky = np.exp(-(min_dist / self.obstacle_influence)**2)
        safe = 1.0 - risky  # Fuzzy negation.

        direction_delta = normalize_angle(self.considered_directions - desired_dir)
        desired = np.exp(-(direction_delta/self.direction_adherence)**2).reshape((-1,))  # Fuzzy equality

        good = np.minimum(safe, desired)  # Fuzzy and.
        best = np.argmax(good)
        return good[best], self.considered_directions[best][0]


LocalPlanner = LocalPlannerNumpy

# vim: expandtab sw=4 ts=4
