"""Collect the Configurator's parameter-freshness reports from a running graph.

Every node with a Configurator (C++ or Python) serves
``<node>/parameter_read_report`` (``std_srvs/srv/Trigger``); the response
message is a JSON report of when each managed parameter was last read and
whether it was read again after its last change. See
docs/configuration-system.md, "Parameter freshness".

    ros2 run iii_drone_configuration parameter_read_report            # every node
    ros2 run iii_drone_configuration parameter_read_report --stale     # changed, not re-read
    ros2 run iii_drone_configuration parameter_read_report --read-once # read only once since configure
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from typing import Dict, Iterable, List, Optional

SERVICE_SUFFIX = "/parameter_read_report"
SERVICE_TYPE = "std_srvs/srv/Trigger"


def find_report_services(node) -> List[str]:
    return sorted(
        name
        for name, types in node.get_service_names_and_types()
        if name.endswith(SERVICE_SUFFIX) and SERVICE_TYPE in types
    )


def request_report(node, service_name: str, timeout_s: float = 2.0) -> Optional[dict]:
    """Call one node's report service; spins node until the answer or the timeout."""
    import rclpy
    from std_srvs.srv import Trigger

    client = node.create_client(Trigger, service_name)
    try:
        if not client.wait_for_service(timeout_sec=timeout_s):
            return None
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        if not future.done() or future.result() is None:
            return None
        return json.loads(future.result().message)
    finally:
        node.destroy_client(client)


def collect_reports(node, timeout_s: float = 2.0, discovery_s: float = 1.0) -> Dict[str, dict]:
    deadline = time.monotonic() + discovery_s
    services: List[str] = []
    while time.monotonic() < deadline:
        services = find_report_services(node)
        time.sleep(0.1)
    reports = {}
    for service in services:
        report = request_report(node, service, timeout_s)
        if report is not None:
            reports[report.get("node", service[: -len(SERVICE_SUFFIX)])] = report
    return reports


def summarize(reports: Dict[str, dict], mode: str) -> List[str]:
    """Lines of the requested view: all, stale (changed and not read since) or read-once."""
    lines = []
    for node_name in sorted(reports):
        report = reports[node_name]
        if mode == "stale":
            names = report.get("stale_after_change", [])
        elif mode == "read-once":
            names = report.get("read_once", [])
        else:
            names = [entry["name"] for entry in report.get("parameters", [])]
        if not names:
            continue
        entries = {entry["name"]: entry for entry in report.get("parameters", [])}
        lines.append(f"{node_name} (configured {report.get('since_configure_s')} s ago)")
        for name in names:
            entry = entries.get(name, {})
            lines.append(
                "  {name}  {kind}  reads={reads} last_read={last} s ago  changes={changes} {fresh}".format(
                    name=name,
                    kind="constant" if entry.get("constant") else "runtime-editable",
                    reads=entry.get("reads"),
                    last=entry.get("last_read_age_s"),
                    changes=entry.get("changes"),
                    fresh="" if entry.get("read_since_change", True) else "NOT READ SINCE CHANGE",
                )
            )
    return lines


def main(argv: Optional[Iterable[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Parameter-freshness reports of the running Configurator nodes.")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--stale", action="store_true", help="runtime-editable parameters changed and not read since")
    group.add_argument("--read-once", action="store_true", help="runtime-editable parameters read exactly once since configure")
    parser.add_argument("--json", action="store_true", help="print the raw reports")
    parser.add_argument("--timeout", type=float, default=2.0, help="per-node service timeout (s)")
    parser.add_argument("--discovery", type=float, default=1.5, help="time to discover report services (s)")
    args, ros_args = parser.parse_known_args(list(argv) if argv is not None else None)

    import rclpy

    rclpy.init(args=ros_args)
    node = rclpy.create_node("parameter_read_report")
    try:
        reports = collect_reports(node, args.timeout, args.discovery)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if args.json:
        print(json.dumps(reports, indent=2, sort_keys=True))
        return 0
    mode = "stale" if args.stale else "read-once" if args.read_once else "all"
    lines = summarize(reports, mode)
    print(f"{len(reports)} Configurator node(s) reported.")
    print("\n".join(lines) if lines else "Nothing to report.")
    return 1 if args.stale and lines else 0


if __name__ == "__main__":
    sys.exit(main())
