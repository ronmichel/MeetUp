"""Reproducible local CPU benchmark for MeetUp.

Usage: python tests/benchmark_routing.py
No network or Home Assistant required. Results depend on hardware and graph.
"""
from osm_fixtures import coverage_for_bbox
import importlib
import statistics
import sys
import time
import types
from pathlib import Path


def load(path, name):
    package = types.ModuleType(name)
    package.__path__ = [str(path / 'custom_components' / 'meetup')]
    sys.modules[name] = package
    return tuple(importlib.import_module(f'{name}.{module}') for module in ('routing', 'uncertainty'))


def benchmark(path, name):
    r, u = load(path, name)
    side = 59
    nodes = {i * side + j: (47.94 + i * .0003, 56.35 + j * .00045) for i in range(side) for j in range(side)}
    links = [(i * side + j, i * side + j + 1) for i in range(side) for j in range(side - 1)]
    links += [(i * side + j, (i + 1) * side + j) for i in range(side - 1) for j in range(side)]
    edges = [r.Edge(a, b, r.distance(nodes[a], nodes[b])) for a, b in links]
    points = [nodes[22 * side + 22], nodes[33 * side + 33], nodes[26 * side + 32]]
    accuracy = [4, 100, 8]
    speeds = (5/3.6,) * len(points)
    coverage = coverage_for_bbox((47.9, 56.3, 48.0, 56.5))
    cold, warm, uncertainty = [], [], []
    nominal = None
    for _ in range(3):
        graph = r.Graph(nodes, edges)
        start = time.perf_counter()
        nominal = r.solve(graph, points, 150, trace=False, speeds=speeds)
        cold.append(time.perf_counter() - start)
        # Different GPS positions to test index and reusable adjacency,
        # rather than a benchmark of identical-position memo hits only.
        for i in range(7):
            q = [(p[0] + .000001 * (i + 1), p[1] - .000001 * (i + 1)) for p in points]
            start = time.perf_counter()
            r.solve(graph, q, 150, trace=False, speeds=speeds)
            warm.append(time.perf_counter() - start)
        selected = {**nominal, 'optimal_latitude': nominal['latitude'], 'optimal_longitude': nominal['longitude'], 'optimal_distance_m': nominal['distance_m'], 'optimal_travel_seconds': nominal['travel_seconds']}
        start = time.perf_counter()
        result = u.estimate(graph, coverage, points, accuracy, selected, speeds, 150)
        uncertainty.append(time.perf_counter() - start)
        assert result['uncertainty_status'] == 'estimated', result
    print(f'{path.name}: {len(nodes)} nodes, {len(edges)} edges, nominal {nominal["distance_m"]:.6f} m')
    print(f'  median cold {statistics.median(cold)*1000:.1f} ms; warm changed GPS {statistics.median(warm)*1000:.1f} ms; {result["uncertainty_scenarios"]} scenarios {statistics.median(uncertainty)*1000:.1f} ms')
    return nominal['distance_m']


if __name__ == '__main__':
    benchmark(Path(__file__).resolve().parents[1], 'benchmark_meetup')
