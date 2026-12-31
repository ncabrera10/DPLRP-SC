#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.12"
# dependencies = ["typer==0.20.0", "loguru==0.7.3", "pydantic==2.10.4"]
# ///
"""Runs the scheduling policies one instance at a time.

Example:
    ./run_experiments.py original --size 30 --policy M-MI-G --policy M-MS-G

Results go to runs/<label>/<policy>/<instance>/. Running the same command
again continues where it stopped: finished instances are skipped and failed ones retried.

The sensitivity options (--parking-minutes, --extra-workers, --no-walking) change one label only;
the files in config/Cabrera and experiments stay the same. See run_sensitivity.sh.
"""

import csv
import fcntl
import hashlib
import os
import platform
import re
import shutil
import signal
import subprocess
import sys
import time
from collections.abc import Iterator
from contextlib import contextmanager
from datetime import datetime
from enum import StrEnum
from pathlib import Path
from types import FrameType
from typing import Annotated

import typer
from loguru import logger
from pydantic import BaseModel

POLICIES_DIR = Path(__file__).resolve().parent
REPOSITORY_DIR = POLICIES_DIR.parents[1]
NEW_RUNS_DIR = REPOSITORY_DIR / "runs"
SCENARIOS_DIR = POLICIES_DIR / "auxiliar"
GUROBI_HOME = Path(os.environ.get("GUROBI_HOME", "/Library/gurobi1400/macos_universal2"))

EXPERIMENT_FILE_BY_SIZE = {30: "Experiments30.txt", 50: "AllExperiments.txt", 100: "AllExperiments.txt"}
MINIMUM_DYNAMISM = 0.10
SEED = 1
# Same memory and time limits as the 2024 cluster jobs.
JAVA_MEMORY = "-Xmx10g"
TIME_LIMIT_SECONDS = 4 * 60 * 60
PROBLEM_PATTERN = re.compile(r"Exception|\bError\b|\b[Pp]roblem\b")
LABEL_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]*")


class RunStatus(StrEnum):
    COMPLETED = "completed"
    COMPLETED_WITH_WARNINGS = "completed_with_warnings"
    FAILED = "failed"
    TIMED_OUT = "timed_out"


class Instance(BaseModel):
    name: str
    experiment_file: str
    line_number: int
    workers: int

    @property
    def dynamism(self) -> float:
        return float(self.name.split("_")[2])

    @property
    def size(self) -> int:
        return int(self.name.split("_")[5])


class Setting(BaseModel):
    """Changes to the configuration of the paper."""

    parking_minutes: int | None
    extra_workers: int
    walking: bool

    def apply(self, configuration: str) -> str:
        if self.parking_minutes is not None:
            configuration = replace_entry(configuration, "PARKING_TIME_MIN", str(self.parking_minutes))
        if not self.walking:
            configuration = replace_entry(configuration, "MAX_WD_B2P", "0")
            configuration = replace_entry(configuration, "ROUTE_WALKING_DISTANCE_LIMIT", "0")
        return configuration


class SessionInfo(BaseModel):
    started_at: datetime
    command: list[str]
    machine: str
    operating_system: str
    power_source: str
    java_version: str
    gurobi_version: str
    git_commit: str
    git_uncommitted_changes: list[str]
    source_hash: str


class ExperimentMismatchError(Exception):
    """The label already holds results of other code or another configuration."""


def replace_entry(configuration: str, key: str, value: str) -> str:
    changed, replacements = re.subn(rf'(<entry key="{key}">)[^<]*', lambda match: match[1] + value, configuration)
    if replacements != 1:
        raise ExperimentMismatchError(f"Expected one {key} in the configuration.")
    return changed


def read_command_output(*command: str) -> str:
    """Returns "unknown" when the command is not available, for example outside macOS or without git."""
    try:
        result = subprocess.run(command, cwd=REPOSITORY_DIR, capture_output=True, text=True, check=True)
    except (OSError, subprocess.CalledProcessError):
        return "unknown"
    return (result.stdout or result.stderr).rstrip()


def compute_source_hash() -> str:
    digest = hashlib.sha256()
    for path in sorted((POLICIES_DIR / "src").rglob("*.java")):
        digest.update(str(path.relative_to(POLICIES_DIR)).encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def collect_session_info() -> SessionInfo:
    return SessionInfo(
        started_at=datetime.now().astimezone(),
        command=sys.argv,
        machine=read_command_output("sysctl", "-n", "machdep.cpu.brand_string", "hw.ncpu", "hw.memsize"),
        operating_system=platform.platform(),
        power_source=read_command_output("pmset", "-g", "batt").partition("\n")[0],
        java_version=read_command_output("java", "-version"),
        gurobi_version=read_command_output("gurobi_cl", "--version").partition("\n")[0],
        git_commit=read_command_output("git", "rev-parse", "HEAD"),
        git_uncommitted_changes=read_command_output("git", "status", "--porcelain").splitlines(),
        source_hash=compute_source_hash(),
    )


def list_instances(size: int) -> list[Instance]:
    experiment_file = EXPERIMENT_FILE_BY_SIZE[size]
    lines = (POLICIES_DIR / "experiments" / experiment_file).read_text().splitlines()
    instances = []
    for line_number, line in enumerate(lines, start=1):
        _, file_name, workers = line.split(";")
        instances.append(
            Instance(
                name=file_name.removesuffix(".txt"),
                experiment_file=experiment_file,
                line_number=line_number,
                workers=int(workers),
            )
        )
    return [instance for instance in instances if instance.size == size and instance.dynamism >= MINIMUM_DYNAMISM]


class Experiment:
    """All the runs stored under one label."""

    def __init__(self, label: str, setting: Setting) -> None:
        self._directory = NEW_RUNS_DIR / label
        self._setting = setting

    @property
    def directory(self) -> Path:
        return self._directory

    def register_session(self, session: SessionInfo) -> None:
        sessions_directory = self._directory / "sessions"
        sessions_directory.mkdir(parents=True, exist_ok=True)
        for path in sessions_directory.glob("*.json"):
            if SessionInfo.model_validate_json(path.read_text()).source_hash != session.source_hash:
                raise ExperimentMismatchError(f"{self._directory} was made with other source code. Use a new label.")
        path = sessions_directory / f"{session.started_at:%Y%m%d-%H%M%S}.json"
        path.write_text(session.model_dump_json(indent=2))

    def write_configuration(self, policy: str) -> None:
        original = (POLICIES_DIR / "config" / "Cabrera" / f"{policy}.xml").read_text()
        result_folder = f"{os.path.relpath(self._directory / policy, POLICIES_DIR)}/"
        configuration = self._setting.apply(replace_entry(original, "RESULT_FOLDER", result_folder))
        path = self._get_configuration_path(policy)
        if path.exists() and path.read_text() != configuration:
            raise ExperimentMismatchError(f"{path} holds another configuration. Use a new label.")
        path.parent.mkdir(exist_ok=True)
        path.write_text(configuration)
        (self._directory / policy).mkdir(exist_ok=True)

    def prepare_instances(self, instances: list[Instance]) -> list[Instance]:
        """With another number of workers, the code needs its own list of instances."""
        extra = self._setting.extra_workers
        path = self._directory / "config" / "instances.txt"
        if extra == 0:
            if path.exists():
                raise ExperimentMismatchError(f"{self._directory} was made with another number of workers.")
            return instances
        everything = [instance for size in EXPERIMENT_FILE_BY_SIZE for instance in list_instances(size)]
        content = "".join(
            f"{line_number};{instance.name}.txt;{instance.workers + extra}\n"
            for line_number, instance in enumerate(everything, start=1)
        )
        if (path.exists() and path.read_text() != content) or (not path.exists() and (self._directory / "runs.csv").exists()):
            raise ExperimentMismatchError(f"{self._directory} was made with another number of workers.")
        path.parent.mkdir(exist_ok=True)
        path.write_text(content)
        experiment_file = os.path.relpath(path, POLICIES_DIR / "experiments")
        changed = {
            instance.name: Instance(
                name=instance.name,
                experiment_file=experiment_file,
                line_number=line_number,
                workers=instance.workers + extra,
            )
            for line_number, instance in enumerate(everything, start=1)
        }
        return [changed[instance.name] for instance in instances]

    def is_complete(self, policy: str, instance: Instance) -> bool:
        """The code opens SummaryStatistics.txt before it writes the routes, so all files are checked."""
        directory = self._directory / policy / instance.name
        expected_lines = {"SummaryStatistics.txt": 2, "RoutesStatistics.txt": instance.workers + 1}
        if not all((directory / name).is_file() for name in ("ActualRoutes.txt", "Decisions.txt", "Trips.txt")):
            return False
        if any(
            not (directory / name).is_file() or len((directory / name).read_text().splitlines()) != lines
            for name, lines in expected_lines.items()
        ):
            return False
        on_demand_requests = int((directory / "SummaryStatistics.txt").read_text().splitlines()[1].split(";")[5])
        return len((directory / "Decisions.txt").read_text().splitlines()) == on_demand_requests + 1

    def run(self, policy: str, instance: Instance) -> RunStatus:
        log_path = self._directory / "logs" / policy / f"{instance.name}.log"
        log_path.parent.mkdir(parents=True, exist_ok=True)
        delete_scenarios()
        started_at = datetime.now().astimezone()
        start = time.monotonic()
        exit_code = self._execute(policy, instance, log_path)
        seconds = time.monotonic() - start
        status = self._determine_status(policy, instance, log_path, exit_code)
        self._record(
            [started_at.isoformat(timespec="seconds"), policy, instance.name, status, exit_code, f"{seconds:.1f}"]
        )
        return status

    def _get_configuration_path(self, policy: str) -> Path:
        return self._directory / "config" / f"{policy}.xml"

    def _execute(self, policy: str, instance: Instance, log_path: Path) -> int | None:
        """Returns the exit code, or None if the run reached the time limit."""
        library = GUROBI_HOME / "lib"
        configuration = os.path.relpath(self._get_configuration_path(policy), POLICIES_DIR / "config")
        command = [
            "java", "-server", JAVA_MEMORY, "--enable-native-access=ALL-UNNAMED",
            f"-Djava.library.path={library}", "-cp", f"build/classes:{library / 'gurobi.jar'}",
            "main.DPLRP_Local", instance.experiment_file, str(instance.line_number), configuration, str(SEED),
        ]  # fmt: skip
        with log_path.open("w") as log_file:
            try:
                return subprocess.run(
                    command, cwd=POLICIES_DIR, stdout=log_file, stderr=subprocess.STDOUT, timeout=TIME_LIMIT_SECONDS
                ).returncode
            except subprocess.TimeoutExpired:
                return None

    def _determine_status(self, policy: str, instance: Instance, log_path: Path, exit_code: int | None) -> RunStatus:
        if exit_code is None:
            return RunStatus.TIMED_OUT
        if exit_code != 0 or not self.is_complete(policy, instance):
            return RunStatus.FAILED
        if PROBLEM_PATTERN.search(log_path.read_text(errors="replace")):
            return RunStatus.COMPLETED_WITH_WARNINGS
        return RunStatus.COMPLETED

    def _record(self, row: list[object]) -> None:
        path = self._directory / "runs.csv"
        is_new = not path.exists()
        with path.open("a", newline="") as file:
            writer = csv.writer(file)
            if is_new:
                writer.writerow(["started_at", "policy", "instance", "status", "exit_code", "seconds"])
            writer.writerow(row)


def delete_scenarios() -> None:
    """A leftover scenario could otherwise hide that a run failed to generate its own."""
    for path in SCENARIOS_DIR.glob("*_scenario_*.txt"):
        path.unlink()


@contextmanager
def lock_working_folder() -> Iterator[None]:
    with (SCENARIOS_DIR / ".lock").open("w") as lock_file:
        try:
            fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            logger.error("Another experiment is running from this folder. Wait for it to finish.")
            raise typer.Exit(1) from None
        yield


def stop_on_termination(signal_number: int, frame: FrameType | None) -> None:
    """Raising here lets subprocess.run stop Java instead of leaving it running alone."""
    raise SystemExit(128 + signal_number)


def main(
    label: Annotated[str, typer.Argument(help="Folder name in runs")],
    size: Annotated[list[int], typer.Option(help="30, 50 or 100; repeat for several")],
    policy: Annotated[list[str], typer.Option(help="For example M-MI-G; repeat for several")],
    limit: Annotated[int, typer.Option(help="Only the first instances of each size, for testing")] = sys.maxsize,
    instance_name: Annotated[list[str] | None, typer.Option(help="Only these instances; repeat for several")] = None,
    parking_minutes: Annotated[int | None, typer.Option(min=0, help="Parking time instead of 5 minutes")] = None,
    extra_workers: Annotated[int, typer.Option(help="Workers added to each instance; -1 removes one")] = 0,
    walking: Annotated[bool, typer.Option(help="--no-walking: every request is served by car")] = True,
) -> None:
    if not LABEL_PATTERN.fullmatch(label):
        raise typer.BadParameter("Use only letters, digits, - and _ in the label.")
    if unknown := set(size) - EXPERIMENT_FILE_BY_SIZE.keys():
        raise typer.BadParameter(f"Unknown sizes: {sorted(unknown)}")
    if unknown := [name for name in policy if not (POLICIES_DIR / "config" / "Cabrera" / f"{name}.xml").is_file()]:
        raise typer.BadParameter(f"No configuration file for: {unknown}")

    signal.signal(signal.SIGTERM, stop_on_termination)
    for directory in (SCENARIOS_DIR, POLICIES_DIR / "output", POLICIES_DIR / "results" / "Cabrera"):
        directory.mkdir(parents=True, exist_ok=True)

    with lock_working_folder():
        if shutil.which("caffeinate"):
            subprocess.Popen(["caffeinate", "-i", "-s", "-w", str(os.getpid())])
        logger.info("Compiling the policy code")
        subprocess.run(["./build.sh"], cwd=POLICIES_DIR, check=True)

        session = collect_session_info()
        if "Battery" in session.power_source:
            logger.warning("Running on battery: solution times may be slower and the Mac may sleep")
        setting = Setting(parking_minutes=parking_minutes, extra_workers=extra_workers, walking=walking)
        experiment = Experiment(label, setting)
        instances = [instance for value in size for instance in list_instances(value)[:limit]]
        if instance_name:
            instances = [instance for instance in instances if instance.name in instance_name]
        try:
            experiment.register_session(session)
            for name in policy:
                experiment.write_configuration(name)
            instances = experiment.prepare_instances(instances)
        except ExperimentMismatchError as error:
            logger.error(str(error))
            raise typer.Exit(1) from None

        runs = [(name, instance) for name in policy for instance in instances]
        pending = [(name, instance) for name, instance in runs if not experiment.is_complete(name, instance)]
        logger.info(f"{len(runs)} runs, {len(runs) - len(pending)} already finished, results in {experiment.directory}")
        unsuccessful = 0
        for position, (name, instance) in enumerate(pending, start=1):
            status = experiment.run(name, instance)
            unsuccessful += status is not RunStatus.COMPLETED
            log = logger.info if status is RunStatus.COMPLETED else logger.warning
            log(f"[{position}/{len(pending)}] {name} {instance.name}: {status}")

    if unsuccessful:
        logger.error(f"{unsuccessful} runs failed or gave warnings. See runs.csv and logs/")
        raise typer.Exit(1)
    logger.info("All runs finished without problems")


if __name__ == "__main__":
    typer.run(main)
