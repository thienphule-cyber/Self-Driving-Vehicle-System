import argparse
import json
import sys

from core.analytics.batch_runner import run_benchmark
from core.config import BENCHMARK_DEFAULT_TRIALS

def parse_point(value: str):
    try:
        x_str, y_str = value.split(",")
        return (float(x_str), float(y_str))
    except ValueError:
        raise argparse.ArgumentTypeError(f"Expected 'x,y' format, got: {value}")
    
def main() -> None:
    parser = argparse.ArgumentParser(description="Benchmark path planning algorithms headlessly.")
    parser.add_argument(
        "--algorithms", type=str, default="dijkstra,a_star,rrt",
        help="Comma-separated list of algorithms to compare (default: all three).",
    )
    parser.add_argument("--trials", type=int, default=BENCHMARK_DEFAULT_TRIALS, help="Trials per algorithm.")
    parser.add_argument("--start", type=parse_point, default=(-3.0, -3.0), help="Start point as 'x,y'.")
    parser.add_argument("--goal", type=parse_point, default=(3.0, 3.0), help="Goal point as 'x,y'.")
    parser.add_argument("--output", type=str, default=None, help="Optional path to save results as JSON.")

    args = parser.parse_args()
    algorithms = [a.strip() for a in args.algorithms.split(",")]

    print(f"Running benchmark: algorithms={algorithms}, trials={args.trials}, "
            f"start={args.start}, goal={args.goal}")
    print("This runs headlessly and much faster than real-time - please wait...\n")

    results = run_benchmark(algorithms, args.start, args.goal, trials=args.trials)

    print_summary_table(results)

    if args.output:
        with open(args.output, "w") as f:
            json.dump(results, f, indent=2)
        print(f"\nFull results saved to {args.output}")

def print_summary_table(results: dict) -> None:
    header = f"{'Algorithm':<12}{'Success':<10}{'Time (s)':<12}{'Path (m)':<12}{'Collisions':<12}{'Plan (ms)':<12}"
    print(header)
    print("-" * len(header))

    for algorithm, summary in results.items():
        success_rate = f"{summary['trials_succeeded']}/{summary['trials_run']}"

        if summary["mean_completion_time_seconds"] is None:
            print(f"{algorithm:<12}{success_rate:<10}{'—':<12}{'—':<12}{'—':<12}{'—':<12}")
            continue

        time_str = f"{summary['mean_completion_time_seconds']:.2f}"
        path_str = f"{summary['mean_path_length_meters']:.2f}"
        collision_str = f"{summary['mean_collision_count']:.2f}"
        plan_str = f"{summary['mean_planning_time_seconds'] * 1000:.2f}"

        print(f"{algorithm:<12}{success_rate:<10}{time_str:<12}{path_str:<12}{collision_str:<12}{plan_str:<12}")

if __name__ == "__main__":
    sys.exit(main())