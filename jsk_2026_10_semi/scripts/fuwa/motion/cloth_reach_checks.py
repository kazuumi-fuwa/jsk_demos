"""ROS-independent checks for a stationary, one-shot cloth-corner reach."""
from dataclasses import dataclass
import math


def finite_vector(values, size, label):
    result = tuple(float(v) for v in values)
    if len(result) != size or not all(math.isfinite(v) for v in result):
        raise ValueError(f'{label}: expected {size} finite values')
    return result


def quaternion(values):
    q = finite_vector(values, 4, 'quaternion xyzw')
    norm = math.hypot(*q)
    if norm < 1e-8:
        raise ValueError('Quaternion must be nonzero')
    return tuple(v / norm for v in q)


@dataclass(frozen=True)
class Observation:
    xyz: tuple
    frame: str
    stamp_ns: int


def check_observation(observation, now_ns, max_age):
    finite_vector(observation.xyz, 3, 'target')
    if observation.frame != 'pelvis':
        raise ValueError('Target must be in pelvis, not camera coordinates')
    age = (now_ns - observation.stamp_ns) / 1e9
    if observation.stamp_ns <= 0 or age < -0.1 or age > max_age:
        raise ValueError(f'Target timestamp invalid/stale: age={age:.3f}s')


def stable_target(samples, now_ns, max_age, tolerance, count=3):
    if len(samples) < count:
        raise ValueError(f'Waiting for {count} distinct target observations')
    samples = samples[-count:]
    for sample in samples:
        check_observation(sample, now_ns, max_age)
    if any(b.stamp_ns <= a.stamp_ns for a, b in zip(samples, samples[1:])):
        raise ValueError('Target timestamps must increase')
    if any(math.dist(a.xyz, b.xyz) > tolerance for a in samples for b in samples):
        raise ValueError('Cloth target is moving or unstable')
    return samples[-1]


def wrist_target(target, offset, bounds=None):
    xyz = finite_vector(target, 3, 'cloth point')
    delta = finite_vector(offset, 3, 'corner-to-wrist offset in pelvis')
    wrist = tuple(a + b for a, b in zip(xyz, delta))
    finite_vector(wrist, 3, 'wrist target')
    if bounds is not None:
        bounds = finite_vector(bounds, 6, 'workspace xmin xmax ymin ymax zmin zmax')
        if any(bounds[i] >= bounds[i + 1] for i in (0, 2, 4)):
            raise ValueError('Workspace lower bounds must be less than upper bounds')
        for point in (xyz, wrist):
            if any(not bounds[2*i] <= value <= bounds[2*i+1]
                   for i, value in enumerate(point)):
                raise ValueError('Cloth or wrist point is outside the configured workspace')
    return wrist


def check_trajectory(trajectory, allowed_joints=None):
    """Accept a JointTrajectory-like object, returning its duration in seconds."""
    names = list(trajectory.joint_names)
    if not names or len(set(names)) != len(names) or not trajectory.points:
        raise ValueError('Empty trajectory or duplicate joint names')
    if allowed_joints is not None and not set(names) <= set(allowed_joints):
        raise ValueError('Unexpected trajectory joints: ' +
                         ', '.join(sorted(set(names) - set(allowed_joints))))
    previous = -1
    for point in trajectory.points:
        finite_vector(point.positions, len(names), 'trajectory positions')
        for field in ('velocities', 'accelerations', 'effort'):
            values = getattr(point, field)
            if values:
                finite_vector(values, len(names), 'trajectory ' + field)
        duration = point.time_from_start
        if not 0 <= duration.nanosec < 1_000_000_000:
            raise ValueError('Invalid trajectory nanoseconds')
        stamp = duration.sec * 1_000_000_000 + duration.nanosec
        if stamp < 0 or stamp <= previous:
            raise ValueError('Trajectory times must be nonnegative and strictly increasing')
        previous = stamp
    if previous <= 0:
        raise ValueError('Trajectory must have positive duration')
    return previous / 1e9


def check_start_state(expected, current, now_ns, max_age=1.0, tolerance=0.03):
    """current maps each joint to (position, ROS observation timestamp)."""
    if not expected:
        raise ValueError('Missing planned start state')
    for name, position in expected.items():
        if name not in current:
            raise ValueError(f'Missing current joint: {name}')
        actual, stamp = current[name]
        if not all(math.isfinite(v) for v in (position, actual)):
            raise ValueError(f'Non-finite joint: {name}')
        age = (now_ns - stamp) / 1e9
        if stamp <= 0 or age < -0.1 or age > max_age:
            raise ValueError(f'Stale joint state: {name}')
        if abs(position - actual) > tolerance:
            raise ValueError(f'Robot moved since planning: {name}; discard plan and retry')


def execute_reviewed_plan(io, plan, observation, mode, confirm):
    """Keep the execution gate testable without ROS or physical hardware."""
    io.display_plan(plan)
    if mode is None:
        return False
    if not confirm(f'EXECUTE {mode.upper()} REACH'):
        return False
    io.revalidate(plan, observation)
    io.execute_plan(plan)
    return True
