#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.12"
# dependencies = ["loguru==0.7.3", "pydantic==2.12.5", "typer==0.21.1"]
# ///
"""Generates the instances of the article, with the random numbers of R.

./generate_instances.py verify                               recreates the instances with seeds 1 to 5 and compares the files
./generate_instances.py create Instance_6_0.1_0.007_CTD_30_3   writes a new instance; the first number is the seed
"""

import math
from enum import StrEnum
from pathlib import Path
from typing import Annotated, Self

import typer
from loguru import logger
from pydantic import BaseModel

GENERATOR_DIR = Path(__file__).resolve().parent
INSTANCES_DIR = GENERATOR_DIR.parents[1] / "data"
HORIZON = 420
MINIMUM_SERVICE_TIME = 20
MAXIMUM_SERVICE_TIME = 35
ORIGINAL_SEEDS = range(1, 6)
HEADER = "id;longitude;latitude;request_node;service_time_min;cluster;type;arrival_time"

app = typer.Typer(add_completion=False, no_args_is_help=True)


class Distribution(StrEnum):
    UTI = "UTI"
    CTI = "CTI"
    CTD = "CTD"


class InstanceAlreadyExistsError(Exception):
    """The instance file is already there."""


class InstanceParameters(BaseModel):
    seed: int
    dynamism: float
    arrival_rate: float
    distribution: Distribution

    @classmethod
    def from_name(cls, name: str) -> Self:
        _, seed, dynamism, arrival_rate, distribution, _, _ = name.split("_")
        return cls(seed=seed, dynamism=dynamism, arrival_rate=arrival_rate, distribution=distribution)


class Location(BaseModel):
    node: str
    latitude: str
    longitude: str
    is_depot: bool
    cluster: int


class Request(BaseModel):
    location: Location
    type: str
    arrival_time: float = 0


class RRandom:
    """Random numbers of R 3.6 or later: Mersenne Twister with rejection sampling."""

    _SIZE = 624

    def __init__(self, seed: int) -> None:
        for _ in range(50):
            seed = self._scramble(seed)
        self._state: list[int] = []
        seed = self._scramble(seed)
        for _ in range(self._SIZE):
            seed = self._scramble(seed)
            self._state.append(seed)
        self._position = self._SIZE

    @staticmethod
    def _scramble(seed: int) -> int:
        return (69069 * seed + 1) & 0xFFFFFFFF

    def _refill(self) -> None:
        for i in range(self._SIZE):
            bits = (self._state[i] & 0x80000000) | (self._state[(i + 1) % self._SIZE] & 0x7FFFFFFF)
            self._state[i] = self._state[(i + 397) % self._SIZE] ^ (bits >> 1) ^ (0x9908B0DF if bits & 1 else 0)
        self._position = 0

    def uniform(self) -> float:
        if self._position == self._SIZE:
            self._refill()
        bits = self._state[self._position]
        self._position += 1
        bits ^= bits >> 11
        bits ^= (bits << 7) & 0x9D2C5680
        bits ^= (bits << 15) & 0xEFC60000
        bits ^= bits >> 18
        return min(max(bits * 2.3283064365386963e-10, 0.5 * 2.328306437080797e-10), 1 - 0.5 * 2.328306437080797e-10)

    def index(self, size: int) -> int:
        bits = math.ceil(math.log2(size))
        while True:
            value = 0
            for _ in range(0, bits + 1, 16):
                value = 65536 * value + math.floor(self.uniform() * 65536)
            value &= (1 << bits) - 1
            if value < size:
                return value

    def sample[T](self, items: list[T], size: int) -> list[T]:
        remaining = list(items)
        selected: list[T] = []
        for _ in range(size):
            position = self.index(len(remaining))
            selected.append(remaining[position])
            last = remaining.pop()
            if position < len(remaining):
                remaining[position] = last
        return selected

    def weighted_index(self, weights: list[float]) -> int:
        total = sum(weights)
        order = sort_decreasing_as_r([weight / total for weight in weights])
        value = self.uniform()
        cumulative = 0.0
        for weight, position in order[:-1]:
            cumulative += weight
            if value <= cumulative:
                return position
        return order[-1][1]


def sort_decreasing_as_r(weights: list[float]) -> list[tuple[float, int]]:
    """Heapsort of R (revsort), which decides the order of equal weights."""
    items = [(0.0, -1), *((weight, position) for position, weight in enumerate(weights))]
    left = len(weights) // 2 + 1
    right = len(weights)
    while True:
        if left > 1:
            left -= 1
            current = items[left]
        else:
            current = items[right]
            items[right] = items[1]
            right -= 1
            if right == 1:
                items[1] = current
                return items[1:]
        i = left
        j = 2 * left
        while j <= right:
            if j < right and items[j][0] > items[j + 1][0]:
                j += 1
            if current[0] <= items[j][0]:
                break
            items[i] = items[j]
            i = j
            j *= 2
        items[i] = current


def read_locations() -> list[Location]:
    path = GENERATOR_DIR / "data.txt"
    logger.debug(f"Reading {path}")
    rows = [line.split(";") for line in path.read_text().splitlines()[1:]]
    return [
        Location(node=node, latitude=latitude, longitude=longitude, is_depot=kind == "depot", cluster=cluster)
        for node, latitude, longitude, kind, cluster in rows
    ]


def compute_weights(distribution: Distribution, time: float) -> list[float]:
    match distribution:
        case Distribution.UTI:
            return [1 / 3, 1 / 3, 1 / 3]
        case Distribution.CTI:
            return [0.5, 0.5, 0.0]
        case Distribution.CTD:
            return [(-0.8 / HORIZON) * time + 0.8, (0.8 / HORIZON) * time + 0.2, 0.0]


def generate_ondemand(parameters: InstanceParameters, clusters: list[list[Location]], random: RRandom) -> list[Request]:
    requests: list[Request] = []
    time = 0.0
    for _ in range(math.ceil(HORIZON * parameters.arrival_rate)):
        if time > HORIZON:
            break
        cluster = clusters[random.weighted_index(compute_weights(parameters.distribution, time))]
        location = random.sample(cluster, 1)[0]
        time += math.log(1 - random.uniform()) / -parameters.arrival_rate
        requests.append(Request(location=location, type="OnDemand", arrival_time=round(time, 2)))
    return requests


def format_number(value: float) -> str:
    return f"{value:.15g}"


def generate_instance(parameters: InstanceParameters, locations: list[Location]) -> str:
    random = RRandom(parameters.seed)
    ondemand = math.ceil(HORIZON * parameters.arrival_rate)
    scheduled = math.ceil((ondemand - ondemand * parameters.dynamism) / parameters.dynamism)
    depot = random.sample([location for location in locations if location.is_depot], 1)[0]
    requests = [Request(location=depot, type="Depot")]
    requests += [Request(location=location, type="Scheduled") for location in random.sample(locations, scheduled)]
    clusters = [[location for location in locations if location.cluster == cluster] for cluster in (1, 2, 3)]
    requests += generate_ondemand(parameters, clusters, random)
    lines = [HEADER]
    for request in requests:
        width = MAXIMUM_SERVICE_TIME - MINIMUM_SERVICE_TIME
        service_time = round(MINIMUM_SERVICE_TIME + width * random.uniform(), 2)
        if request.type == "Depot":
            service_time = 0.0
        if request.arrival_time + service_time > HORIZON:
            continue
        location = request.location
        fields = [str(len(lines)), format_number(float(location.longitude)), format_number(float(location.latitude))]
        fields += [location.node, format_number(service_time), str(location.cluster), request.type]
        lines.append(";".join([*fields, format_number(request.arrival_time)]))
    return "\n".join(lines) + "\n"


@app.command()
def verify() -> None:
    """Recreate every instance with an original seed and compare it with its file."""
    locations = read_locations()
    paths = sorted(path for path in INSTANCES_DIR.glob("Instance_*.txt") if int(path.stem.split("_")[1]) in ORIGINAL_SEEDS)
    different = [
        path.name
        for path in paths
        if generate_instance(InstanceParameters.from_name(path.stem), locations) != path.read_text()
    ]
    logger.info(f"{len(paths) - len(different)} of {len(paths)} instances are identical")
    if different:
        logger.error(f"Different: {different[:10]}")
        raise typer.Exit(1)


@app.command()
def create(
    names: list[str],
    output: Annotated[Path, typer.Option(help="Folder of the new files")] = INSTANCES_DIR,
) -> None:
    """Write new instances. Existing files are never overwritten."""
    locations = read_locations()
    for name in names:
        path = output / f"{name}.txt"
        if path.exists():
            raise InstanceAlreadyExistsError(path)
        logger.info(f"Writing {path}")
        path.write_text(generate_instance(InstanceParameters.from_name(name), locations))


if __name__ == "__main__":
    app()
