#!/usr/bin/env python3
"""Write move_group's robot_description* parameters as a params file for RViz.

Read only: lists and reads parameters of a running node; changes nothing.
The MoveIt RViz displays need robot_description_semantic and kinematics, which
move_group keeps as parameters. `ros2 param dump` was unreliable for this large
node, so the parameter services are called directly.

  python3 tools/copy_moveit_params.py OUTPUT.yaml [--node /move_group]
"""
import argparse
import sys

import yaml


def nested(flat):
    """{'a.b': 1} -> {'a': {'b': 1}} (ROS params file layout)."""
    out = {}
    for name, value in sorted(flat.items()):
        *parents, leaf = name.split('.')
        level = out
        for key in parents:
            level = level.setdefault(key, {})
        level[leaf] = value
    return out


def params_file(flat):
    return {'/**': {'ros__parameters': nested(flat)}}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('output')
    p.add_argument('--node', default='/move_group')
    p.add_argument('--timeout', type=float, default=20.)
    args = p.parse_args()
    import rclpy
    from rclpy.parameter import parameter_value_to_python
    from rcl_interfaces.srv import GetParameters, ListParameters
    rclpy.init()
    node = rclpy.create_node('fuwa_copy_moveit_params')
    try:
        clients = {}

        def call(srv, name, request):
            if name not in clients:
                clients[name] = node.create_client(srv, f'{args.node}/{name}')
                if not clients[name].wait_for_service(timeout_sec=args.timeout):
                    raise RuntimeError(f'{args.node}/{name} unavailable')
            future = clients[name].call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
            if future.result() is None:
                raise RuntimeError(f'{args.node}/{name} timed out')
            return future.result()

        def get(names):
            values = call(GetParameters, 'get_parameters', GetParameters.Request(names=names)).values
            return dict(zip(names, values)) if len(values) == len(names) else None
        # prefixes=['robot_description'] would match only 'robot_description.*', so list all.
        names = list(call(ListParameters, 'list_parameters',
                          ListParameters.Request(prefixes=[], depth=0)).result.names)
        names = [n for n in names if n.startswith('robot_description')]
        if 'robot_description_semantic' not in names:
            raise RuntimeError(f'{args.node} has no robot_description_semantic')
        # A listed but undeclared name (move_group has some joint_limits entries like that)
        # empties the whole response: fetch in chunks, then one by one, and skip those.
        raw, skipped = {}, []
        for i in range(0, len(names), 40):
            chunk = names[i:i + 40]
            got = get(chunk)
            if got is None:
                got = {}
                for name in chunk:
                    one = get([name])
                    if one is None:
                        skipped.append(name)
                    else:
                        got.update(one)
            raw.update(got)
        flat = {n: parameter_value_to_python(v) for n, v in raw.items()}
        # Unset values and empty lists have no type in a params file; RViz aborts on them.
        flat = {n: v for n, v in flat.items() if v is not None and v != []}
        if 'robot_description_semantic' not in flat:
            raise RuntimeError(f'{args.node} returned no robot_description_semantic')
        if skipped:
            print(f'Skipped {len(skipped)} listed but unreadable parameters (e.g. {skipped[0]})', flush=True)
        with open(args.output, 'w') as f:
            yaml.safe_dump(params_file(flat), f, sort_keys=True)
        print(f'{len(flat)} parameters from {args.node} -> {args.output}', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError) as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(1)
