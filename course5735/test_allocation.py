import itertools
import pathlib
import unittest

from allocation import decode, estimate, greedy, pso, validate_routes
from mission import load_scene

SCENE = load_scene(pathlib.Path(__file__).with_name('facility.json'))
IDS = sorted(SCENE['points'])


class AllocationTests(unittest.TestCase):
    def test_keys_and_cut_extremes(self):
        self.assertEqual(decode(IDS, [0, 0, 0, 0, 0, 0, 0]), [IDS[:1], IDS[1:]])
        self.assertEqual(decode(IDS, [5, 4, 3, 2, 1, 0, 1]), [IDS[:0:-1], IDS[:1]])

    def test_greedy_reserves_last_point_and_breaks_ties(self):
        scene = dict(SCENE, start_m=[(0, 0, 0), (0, 0, 0)],
                     points={k: (1, 0, 0) for k in reversed(IDS)})
        self.assertEqual(greedy(scene), [IDS[:5], IDS[5:]])

    def test_validation_rejects_duplicate_missing_and_empty(self):
        for routes in [[IDS[:3], IDS[2:5]], [IDS, []], [IDS[:3], IDS[3:5]], [IDS]]:
            with self.subTest(routes=routes), self.assertRaises(ValueError):
                validate_routes(SCENE, routes)

    def test_seed_repeats_and_trace_never_degrades(self):
        for seed in (7, 19, 42, 73, 101):
            with self.subTest(seed=seed):
                a = pso(SCENE, seed, 36, 90)
                self.assertEqual(a, pso(SCENE, seed, 36, 90))
                validate_routes(SCENE, a['routes'])
                curve = a['best_curve']
                self.assertEqual(len(curve), 91)
                self.assertEqual(curve, sorted(curve, reverse=True))
                self.assertEqual(curve[-1], estimate(SCENE, a['routes'])[1])

    def test_estimate_matches_exhaustive_oracle_bound(self):
        _, best = estimate(SCENE, pso(SCENE, 42, 36, 90)['routes'])
        exact = min(estimate(SCENE, [p[:cut], p[cut:]])[1]
                    for p in itertools.permutations(IDS) for cut in range(1, 6))
        self.assertGreaterEqual(best, exact)
