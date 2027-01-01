# The Dynamic Park-and-Loop Routing Problem: code, instances and solutions

Companion repository of the article *The Dynamic Park-and-Loop Routing Problem*, by Nicolás Cabrera, Jean-François Cordeau and Jorge E. Mendoza.

| Folder or file | Content |
| --- | --- |
| `data/` | Instance files |
| `instances_paper.txt` | The 270 instances used in the article. The other files in `data/` are not used |
| `solutions/<policy>/` | Routes of the 18 scheduling policies on the 270 instances |
| `solutions/PerfectInformation/` | Best routes with perfect information, for the 180 instances with 30 or 50 requests. They are optimal for 178 of them (see `paper_results/`) |
| `departures/<policy>/` | Departure and completion time of each trip of the policies |
| `paper_results/` | Results behind the tables and figures, as CSV |
| `code/policies/` | Java code of the scheduling policies |
| `code/perfect_information_bound/` | Java code of the branch and price that computes the perfect information bound |
| `code/instance_generator/` | Instance generator |
| `src/`, `lib/`, `config/` | Solution checker in Java |
| `check_departures.py` | Checker in Python that also uses the departure times |

## Instances

Names follow `Instance_<seed>_<degree of dynamism>_<arrival rate>_<distribution>_<requests>_<workers>.txt`.

Node 1 is the depot. Each line gives the coordinates, the service time in minutes, the type (`Depot`, `Scheduled` or `OnDemand`) and the arrival time in minutes from the start of the day (0 for scheduled requests).

## Policies

Names read offline policy, routing policy, acceptance policy. For example, `P-PS-G`.

| Part | Values |
| --- | --- |
| Offline | `M` non-anticipatory, `P` potential-based |
| Routing | `MI` best insertion, `MS` inter-route, `PI` and `PS` the same two with potential |
| Acceptance | `G` greedy, `MK-50` multi-knapsack, `R-50` rollout |

`PI` and `PS` are combined only with the offline policy `P`.

## Solution files

`Routes_<instance>.txt` has one line per arc, in the order in which each worker travels:

```
tail;head;mode;worker        mode: 1 driving, 2 walking
```

`Trips_<instance>.txt` has a header. `Completion` is the time when the worker finishes at `To`, including parking and service.

## Rules checked

Driving at 20 km/h, walking at 4 km/h, 5 minutes to park. Each worker is limited to 420 minutes and 5 km of walking, with at most 2.5 km between two points and 120 minutes per walking subtour.

**Java checker.** It reads only the routes and assumes that workers leave as early as possible and wait at the customer. It does not check the 120-minute limit of the subtours. It needs Java 17 or later:

```
mkdir -p bin
javac -encoding UTF-8 -d bin -cp "lib/jdom-2.0.6.1.jar:lib/jgrapht-jdk1.6.jar" $(find src -name '*.java')
java -cp "bin:lib/jdom-2.0.6.1.jar:lib/jgrapht-jdk1.6.jar" main.Main
```

It checks the folder `SOLUTIONS_FOLDER` of `config/parametersGlobal.xml` and writes one report per solution in `results/`. To check your own solutions, put the files in a new folder in `solutions/` and change `SOLUTIONS_FOLDER` and `ALGORITHM_NAME`.

**Python checker.** It checks all the rules above and that no worker leaves for an on-demand request before it arrives, waiting only at the depot. It works on the policies of this repository, not on `PerfectInformation`, where workers may leave before a request arrives. It needs Python 3.9 or later and no packages:

```
python3 check_departures.py             # all policies
python3 check_departures.py P-PS-G      # one policy
```

## Results

| File in `paper_results/` | One row per |
| --- | --- |
| `policies.csv` | Policy and instance |
| `perfect_information_bound.csv` | Instance with 30 or 50 requests: upper bound on the on-demand requests that can be served with perfect information (`bound`), and requests served by the best solution found (`best_solution`). If `is_exact` is `true`, both are equal and optimal |
| `gaps_to_bound.csv` | Policy and instance: bound minus requests served |
| `sensitivity.csv` | Setting, policy and instance: other parking times, no walking, and one worker more or fewer, with greedy acceptance |

The bound is not proven optimal for `Instance_1_0.1_0.012_CTI_50_6` and `Instance_2_0.95_0.113_CTD_50_6`: the search stopped after one hour, with a difference of one request between the bound and the best solution. The article reports the gaps for a degree of dynamism of 0.75 or more.

Rates are percentages of the on-demand requests. Times of the workers are minutes added over all workers.

## Running the code

It needs Java 17 or later, Gurobi with a license, and [uv](https://docs.astral.sh/uv/) for the Python scripts. The article used Java 25, Gurobi 14.0.0 and macOS. The scripts look for Gurobi in `/Library/gurobi1400/macos_universal2`; for another place, set `GUROBI_HOME` to the folder that contains `lib/gurobi.jar`.

**Policies.** Results go to `runs/<label>/<policy>/<instance>/`. The same command continues a run that was stopped:

```
cd code/policies
./run_experiments.py my-run --size 30 --policy P-PS-G
./run_sensitivity.sh
```

`--size` is 30, 50 or 100. `--size` and `--policy` can be repeated. The settings of each policy are in `config/Cabrera/`. Do not run two experiments at the same time from the same copy of the folder, because they share temporary files.

**Perfect information bound.** The first command compiles. The second computes the exact bound of one instance, by its line in `experiments/Experiments30.txt`. The third runs the 45 instances with 30 requests and a degree of dynamism of 0.75 or more, and the fourth the other 45 with 30 requests. The last one runs instances with 50 requests, by their lines in `experiments/AllExperiments.txt`: here two instances, at most two at the same time. The last three need macOS:

```
cd code/perfect_information_bound
./build.sh
./run.sh Experiments30.txt 10 bpc_30_walking.xml 2
./run_bound_walking.sh my-bound 2
./run_bound_walking.sh my-bound-low 2 low
./run_bound_larger.sh my-bound-50 2 54 76
```

**Instance generator.** `verify` recreates the instances with seeds 1 to 5 and compares them with `data/`:

```
cd code/instance_generator
./generate_instances.py verify
```

`data.txt` contains the locations in Vienna from the testbed of Zhang et al. (2023), cited in the article.

**Tests.** `./build.sh`, then `./run_tests.sh`, in `code/policies` and in `code/perfect_information_bound`.

## Third-party software

The bound uses [jORLib](https://github.com/jkinable/jorlib) (LGPL 2.1) and SLF4J (MIT), included in `code/perfect_information_bound/lib/`. The checker uses JDOM and JGraphT. Gurobi is not included.

## Earlier version

This version replaces the files published in 2024, which are in the history of the repository.
