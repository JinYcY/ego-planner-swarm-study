import argparse
import csv
import gzip
import json
import math
from pathlib import Path
from statistics import mean, pstdev

from allocation import DEMO_SEED, estimate, greedy, pso, validate_routes

SEEDS = (7, 19, DEMO_SEED, 73, 101)


def load(path):
    return json.loads(path.read_text())


def verify(run, method):
    scene = load(run / 'scene.json')
    allocation = load(run / 'allocation.json')
    result = load(run / 'result.json')
    routes = allocation['routes']
    validate_routes(scene, routes)
    assert allocation['algorithm'] == method and result['map_id'] == scene['map_id'] == allocation['map_id']
    replayed = pso(scene, DEMO_SEED) if method == 'pso' else {'routes': greedy(scene)}
    assert all(allocation[k] == json.loads(json.dumps(v)) for k, v in replayed.items())
    distances, (longest, total) = estimate(scene, routes)
    assert allocation['estimated_per_drone_m'] == distances
    assert allocation['estimated_longest_m'] == longest and allocation['estimated_total_m'] == total
    assert result['status'] == 'complete' and result['arrived'] == result['total_points'] == 6
    assert result['arrival_radius_m'] == scene['arrival_radius_m'] and result['timeout_s'] == scene['timeout_s']
    start, radius = result['start_ns'], scene['arrival_radius_m']
    with gzip.open(run / 'odometry.csv.gz', 'rt', newline='') as log:
        samples = [[], []]
        for row in csv.DictReader(log):
            samples[int(row['drone_id'])].append((int(row['stamp_ns']), tuple(float(row[f'{axis}_m']) for axis in 'xyz')))
    finish, measured, plan_start = [], [], []
    for i, series in enumerate(samples):
        assert all(t0 < t1 for (t0, _), (t1, _) in zip(series, series[1:]))
        before = [(stamp, pos) for stamp, pos in series if stamp <= start]
        stamp, previous = before[-1]
        assert start - stamp < 250_000_000 and math.dist(previous, scene['start_m'][i]) <= 0.05
        events, length = [], 0.0
        for stamp, pos in series[len(before):]:
            elapsed = (stamp - start) / 1e9
            assert 0 < elapsed <= scene['timeout_s']
            length += math.dist(pos, previous)
            previous = pos
            point = routes[i][len(events)]
            offset = math.dist(pos, scene['points'][point])
            if offset <= radius:
                events.append({'point': point, 'stamp_ns': stamp, 'elapsed_s': elapsed,
                               'odometry_m': list(pos), 'distance_to_point_m': offset})
                if len(events) == len(routes[i]):
                    break
        vehicle = result['vehicles'][i]
        assert vehicle['complete'] and vehicle['id'] == i
        assert len(events) == len(routes[i]) and events == vehicle['arrivals']
        finish.append(events[-1]['elapsed_s'])
        measured.append(length)
        plan_start.append((vehicle['first_bspline_ns'] - start) / 1e9)
        assert finish[-1] == vehicle['finish_s'] and math.isclose(length, vehicle['odometry_distance_m'])
    assert 0 <= min(plan_start) <= max(plan_start) < min(finish)  # both planning intervals overlap
    assert max(finish) == result['makespan_s'] and math.isclose(sum(measured), result['total_odometry_distance_m'])
    return scene, allocation, result


def sweep(scene):
    data = []
    for seed in SEEDS:
        allocation = pso(scene, seed)
        _, (longest, total) = estimate(scene, allocation['routes'])
        data.append({'seed': seed, 'longest_m': longest, 'total_m': total,
                     'routes': allocation['routes'], 'best_curve': allocation['best_curve']})
    longest = [row['longest_m'] for row in data]
    return {'selected_demo_seed': DEMO_SEED, 'runs': data, 'longest_mean_m': mean(longest),
            'longest_population_std_m': pstdev(longest), 'longest_min_m': min(longest), 'longest_max_m': max(longest)}


def main():
    parser = argparse.ArgumentParser(description='Replay raw odometry and compare the two complete course runs')
    parser.add_argument('greedy', type=Path)
    parser.add_argument('pso', type=Path)
    args = parser.parse_args()
    runs = [verify(getattr(args, method), method) for method in ('greedy', 'pso')]
    assert runs[0][0] == runs[1][0]
    comparison = {'scene': runs[0][0]['map_id'], 'offline_pso': sweep(runs[0][0]),
                  'simulations': [dict(r, allocation=a) for _, a, r in runs]}
    print(json.dumps(comparison, indent=2))


if __name__ == '__main__':
    main()
