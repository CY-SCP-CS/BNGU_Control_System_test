"""Replay TinyMPC work against hypothetical 1 kHz firmware loads, in us."""
import argparse
import csv
import sys
from collections import defaultdict


def response(work, slots):
    """Preempt at each tick. A job still running at its deadline is discarded."""
    for tick, busy in enumerate(slots):
        if work <= 1000 - busy:
            return tick * 1000 + busy + work
        work -= 1000 - busy
    return None


def read_trace(stream):
    groups = defaultdict(list)
    for row in csv.DictReader(stream):
        period = int(row["period_ms"])
        budget = int(row["budget"])
        key = (period, budget, row["step_deg"], row["joint_deg"], row["speed_rad_s"])
        jobs = groups[key]
        n = int(row["iterations"])
        solved = int(row["solved"])
        if (period not in (5, 10) or int(row["release_ms"]) != len(jobs)*period
                or not 1 <= n <= budget or solved not in (0, 1)):
            raise ValueError(f"Invalid or out-of-sequence job: {row}")
        jobs.append((n, solved))
    if not groups or any(len(jobs)*key[0] != 2000 for key, jobs in groups.items()):
        raise ValueError("Expected complete two-second traces")
    return groups


def replay(jobs, slots, fixed, per_iter):
    late = failed_on_time = peak_response = peak_work = 0
    for n, solved in jobs:
        work = fixed + n*per_iter
        peak_work = max(peak_work, work)
        elapsed = response(work, slots)
        if elapsed is None:
            late += 1
        else:
            peak_response = max(peak_response, elapsed)
            failed_on_time += not solved
    return late, failed_on_time, peak_response, peak_work


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace")
    parser.add_argument("--base-us", type=int, nargs="+", default=[380, 580, 780],
                        help="Other work every ms, excluding the 200 Hz burst")
    parser.add_argument("--burst-us", type=int, default=100, help="Extra work every fifth ms")
    parser.add_argument("--fixed-us", type=int, default=50, help="Once per solve")
    parser.add_argument("--iter-us", type=int, nargs="+", default=[50, 100, 150],
                        help="CPU time per ADMM iteration")
    args = parser.parse_args()
    if (min(*args.base_us, args.burst_us, args.fixed_us) < 0 or min(args.iter_us) <= 0
            or max(args.base_us)+args.burst_us >= 1000):
        parser.error("Use nonnegative times, positive iteration cost and a baseline under 1 ms per tick")
    with open(args.trace, encoding="utf-8-sig", newline="") as stream:
        groups = read_trace(stream)
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow("Hz,budget,step_deg,joint_deg,speed_rad_s,base_us,burst_us,other_pct,"
                 "fixed_us,iter_us,available_us,full_budget_iter_limit_us,calls,late,"
                 "unsolved_on_time,max_on_time_response_us,max_demand_us".split(","))
    for (period, budget, step, joint, speed), jobs in sorted(groups.items()):
        for base in args.base_us:
            slots = ([base]*4 + [base + args.burst_us]) * (period//5)
            available = 1000*period - sum(slots)
            threshold = (available-args.fixed_us)/budget
            for cost in args.iter_us:
                out.writerow([1000//period, budget, step, joint, speed, base, args.burst_us,
                              sum(slots)/(10*period), args.fixed_us, cost, available,
                              threshold, len(jobs), *replay(jobs, slots, args.fixed_us, cost)])


if __name__ == "__main__":
    main()
