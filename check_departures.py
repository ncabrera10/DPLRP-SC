#!/usr/bin/env python3
"""Checks the policy solutions together with their departure times. Needs only Python 3.9 or later.

Usage:
    python3 check_departures.py              all policies
    python3 check_departures.py P-PS-G       one or more policies

It recalculates every distance and time from the instance file, and checks that:
- each route is continuous, starts and ends at the depot, and lasts at most 420 minutes, waiting included
- a worker walks at most 5 km in total, 2.5 km between two points and 120 minutes per walking subtour
- each walking subtour returns to the parked car
- all scheduled requests are served, and no request is served twice
- the number of on-demand requests served is the one in paper_results/policies.csv
- no worker leaves for an on-demand request before it arrives, trips do not overlap, and workers wait only at the depot
"""
import csv
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DEPOT, DRIVE, WALK = 1, 1, 2
DRIVING_SPEED, WALKING_SPEED, PARKING = 20, 4, 5
MAX_ROUTE, MAX_SUBTOUR = 420, 120
MAX_WALK_ARC, MAX_WALK_ROUTE = 2.5, 5
EPS = 1e-4


def distance(a, b):
    """Great-circle distance in km between two (longitude, latitude) points."""
    if a == b:
        return 0.0
    lat_a, lat_b = math.radians(a[1]), math.radians(b[1])
    cosine = math.sin(lat_a) * math.sin(lat_b) + math.cos(lat_a) * math.cos(lat_b) * math.cos(math.radians(a[0] - b[0]))
    return math.degrees(math.acos(min(1, cosine))) * 111.18957696


def read_rows(path):
    with open(path, newline="") as file:
        return list(csv.DictReader(file, delimiter=";"))


def check(policy, name, expected):
    """Returns the list of problems of one solution."""
    problems = []
    nodes = {int(r["id"]): r for r in read_rows(ROOT / "data" / f"Instance_{name}.txt")}
    point = {i: (float(r["longitude"]), float(r["latitude"])) for i, r in nodes.items()}
    service = {i: float(r["service_time_min"]) for i, r in nodes.items()}

    routes, trips = defaultdict(list), defaultdict(list)
    for line in (ROOT / "solutions" / policy / f"Routes_{name}.txt").read_text().split():
        tail, head, mode, worker = map(int, line.split(";"))
        routes[worker].append((tail, head, mode))
    for r in read_rows(ROOT / "departures" / policy / f"Trips_{name}.txt"):
        arc = (int(r["From"]), int(r["To"]), int(r["Mode"]))
        trips[int(r["Worker"])].append((*arc, float(r["Departure"]), float(r["Completion"])))

    if len(routes) > int(name.split("_")[-1]):
        problems.append("more routes than workers")
    served = Counter()
    for worker in routes.keys() | trips.keys():
        arcs = routes[worker]
        # Arcs from a node to itself take no time and are not in the trips
        if [t[:3] for t in trips[worker]] != [a for a in arcs if a[0] != a[1]]:
            problems.append(f"worker {worker}: trips differ from the route")
            continue
        if arcs[0][0] != DEPOT or arcs[-1][1] != DEPOT or any(a[1] != b[0] for a, b in zip(arcs, arcs[1:])):
            problems.append(f"worker {worker}: route not continuous")
        now = walked = subtour = 0.0
        car = None
        for tail, head, mode, departure, completion in trips[worker]:
            km = distance(point[tail], point[head])
            back = False
            if mode == DRIVE:
                if car is not None:
                    problems.append(f"worker {worker}: drives before returning to the car")
                    car = None
                minutes = km / DRIVING_SPEED * 60 + (0 if head == DEPOT else PARKING + service[head])
            else:
                if car is None:
                    car, subtour = tail, 0.0
                back = head == car
                minutes = km / WALKING_SPEED * 60 + (0 if back else service[head])
                walked += km
                subtour += minutes
                if km > MAX_WALK_ARC + EPS:
                    problems.append(f"worker {worker}: walks {km:.3f} km between two points")
                if back:
                    if subtour > MAX_SUBTOUR + EPS:
                        problems.append(f"worker {worker}: subtour of {subtour:.2f} minutes")
                    car = None
            if abs(completion - departure - minutes) > 0.01:
                problems.append(f"worker {worker}: wrong duration from {tail} to {head}")
            if departure < now - EPS:
                problems.append(f"worker {worker}: leaves {tail} before finishing there")
            if tail != DEPOT and departure > now + EPS:
                problems.append(f"worker {worker}: waits outside the depot, at {tail}")
            if head != DEPOT and not back:
                served[head] += 1
                if departure < float(nodes[head]["arrival_time"]) - EPS:
                    problems.append(f"worker {worker}: leaves for {head} before it arrives")
            now = completion
        if car is not None:
            problems.append(f"worker {worker}: subtour not closed")
        if now > MAX_ROUTE + EPS:
            problems.append(f"worker {worker}: route ends at {now:.2f} minutes")
        if walked > MAX_WALK_ROUTE + EPS:
            problems.append(f"worker {worker}: walks {walked:.3f} km")

    problems += [f"request {i} served {n} times" for i, n in served.items() if n > 1]
    problems += [f"scheduled request {i} not served" for i, r in nodes.items() if r["type"] == "Scheduled" and not served[i]]
    on_demand = sum(nodes[i]["type"] == "OnDemand" for i in served)
    if on_demand != expected:
        problems.append(f"serves {on_demand} on-demand requests, not {expected}")
    return problems


def main():
    with open(ROOT / "paper_results" / "policies.csv", newline="") as file:
        expected = {(r["policy"], r["instance"][len("Instance_"):]): int(r["served"]) for r in csv.DictReader(file)}
    known = sorted({policy for policy, _ in expected})
    policies = sys.argv[1:] or known
    if unknown := set(policies) - set(known):
        sys.exit(f"Unknown policies: {', '.join(sorted(unknown))}. Use: {', '.join(known)}")
    failed = 0
    for policy in policies:
        names = [name for p, name in expected if p == policy]
        wrong = {name: problems for name in names if (problems := check(policy, name, expected[policy, name]))}
        failed += len(wrong)
        print(f"{policy}: {len(names) - len(wrong)} of {len(names)} solutions valid")
        for name, problems in wrong.items():
            print(f"  {name}: {'; '.join(problems)}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
