import math
import random


DEMO_SEED = 42
OFFLINE_SEEDS = (7, 19, 42, 73, 101)
PARTICLES = 36
ITERATIONS = 90


def validate_routes(scene, routes):
    if (len(scene['start_m']) != 2 or len(scene['points']) != 6 or len(routes) != 2
            or not all(1 <= len(route) <= 5 for route in routes)
            or sorted(k for route in routes for k in route) != sorted(scene['points'])):
        raise ValueError('six distinct inspection points must be visited once across two nonempty routes')


def estimate(scene, routes):
    distances = []
    for start, route in zip(scene['start_m'], routes):
        path = [start] + [scene['points'][k] for k in route]
        distances.append(sum(math.dist(a, b) for a, b in zip(path, path[1:])))
    return distances, (max(distances), sum(distances))


def greedy(scene):
    remaining = set(scene['points'])
    tails = list(scene['start_m'])
    routes = [[], []]
    while remaining:
        _, i, k = min((math.dist(tails[i], scene['points'][k]), i, k)
                      for i in range(2) for k in remaining
                      if len(remaining) > 1 or not routes[i] or routes[1 - i])
        routes[i].append(k)
        tails[i] = scene['points'][k]
        remaining.remove(k)
    return routes


def decode(ids, position):
    order = [k for _, k in sorted(zip(position[:-1], ids))]
    cut = min(5, 1 + int(position[-1] * 5))
    return [order[:cut], order[cut:]]


def pso(scene, seed=DEMO_SEED, particles=PARTICLES, iterations=ITERATIONS):
    if particles < 1 or iterations < 0:
        raise ValueError('PSO requires positive swarm size and nonnegative iteration count')
    ids = sorted(scene['points'])
    rng = random.Random(seed)
    dimensions = len(ids) + 1
    positions = [[rng.random() for _ in range(dimensions)] for _ in range(particles)]
    velocities = [[rng.uniform(-0.25, 0.25) for _ in range(dimensions)] for _ in range(particles)]
    personal = [x[:] for x in positions]
    scores = [estimate(scene, decode(ids, x))[1] for x in positions]
    leader = min(range(particles), key=scores.__getitem__)
    history = [scores[leader]]
    for _ in range(iterations):
        global_best = personal[leader][:]
        for i, (x, v, best) in enumerate(zip(positions, velocities, personal)):
            for j in range(dimensions):
                step = (0.72 * v[j] + 1.49 * rng.random() * (best[j] - x[j])
                        + 1.49 * rng.random() * (global_best[j] - x[j]))
                v[j] = max(-0.25, min(0.25, step))
                x[j] = max(0.0, min(1.0, x[j] + v[j]))
            score = estimate(scene, decode(ids, x))[1]
            if score < scores[i]:
                personal[i], scores[i] = x[:], score
        leader = min(range(particles), key=scores.__getitem__)
        history.append(scores[leader])
    return {'routes': decode(ids, personal[leader]), 'seed': seed, 'particles': particles,
            'iterations': iterations, 'best_curve': history}
