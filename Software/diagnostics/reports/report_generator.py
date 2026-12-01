"""Markdown report generation from health, errors and metrics."""

from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path

from error_reporter import ErrorReporter
from health_status import HealthMonitor
from performance_metrics import MetricRegistry


class ReportGenerator:
    """Assembles a Markdown diagnostics report."""

    def __init__(self, vehicle: str = "ADE-450") -> None:
        self.vehicle = vehicle

    # -- sections -------------------------------------------------------------

    def render(self, health: HealthMonitor, errors: ErrorReporter | None = None,
               metrics: MetricRegistry | None = None) -> str:
        lines = [f"# Diagnostics report - {self.vehicle}", ""]
        lines.append(f"_Generated {datetime.now(timezone.utc).isoformat(timespec='seconds')}_")
        lines.append("")

        lines += self._health_section(health)
        if errors is not None:
            lines += self._errors_section(errors)
        if metrics is not None:
            lines += self._metrics_section(metrics)
        return "\n".join(lines) + "\n"

    def _health_section(self, health: HealthMonitor) -> list[str]:
        lines = ["## Health", "", "| Component | Severity | Detail |",
                 "| --- | --- | --- |"]
        for name in sorted(health.components):
            component = health.components[name]
            lines.append(f"| {name} | {component.severity} | {component.detail or '-'} |")
        lines.append("")
        lines.append(f"**Overall: {health.overall()}**")
        lines.append("")
        return lines

    def _errors_section(self, errors: ErrorReporter) -> list[str]:
        lines = ["## Errors", ""]
        if not errors.events:
            lines.append("_No errors reported._")
            lines.append("")
            return lines
        lines += ["| Code | Component | Severity | Summary | Count |",
                  "| --- | --- | --- | --- | --- |"]
        for event in errors.events:
            lines.append(f"| {event.code} | {event.component} | {event.severity} | "
                         f"{event.summary} | {event.count} |")
        lines.append("")
        if errors.should_disarm():
            lines.append("**A disarm-triggering error is present.**")
            lines.append("")
        return lines

    def _metrics_section(self, metrics: MetricRegistry) -> list[str]:
        lines = ["## Performance metrics", ""]
        stats = metrics.all_stats()
        if not stats:
            lines.append("_No metrics recorded._")
            lines.append("")
            return lines
        lines += ["| Metric | Count | Min | Mean | p95 | Max |",
                  "| --- | --- | --- | --- | --- | --- |"]
        for name, s in sorted(stats.items()):
            lines.append(f"| {name} | {s.count} | {s.min:.4g} | {s.mean:.4g} | "
                         f"{s.p95:.4g} | {s.max:.4g} |")
        lines.append("")
        return lines

    # -- output -------------------------------------------------------------

    def save(self, path: str | Path, **kwargs) -> Path:
        report = self.render(**kwargs)
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(report, encoding="utf-8")
        return path


def main() -> int:
    """CLI: write a report from a health snapshot JSON file."""
    import argparse

    parser = argparse.ArgumentParser(description="Generate a diagnostics report")
    parser.add_argument("health_json", help="path to a health snapshot JSON")
    parser.add_argument("--output", default="diagnostics_report.md")
    args = parser.parse_args()

    import json
    health = HealthMonitor.from_dict(json.loads(Path(args.health_json).read_text()))
    out = ReportGenerator().save(args.output, health=health)
    print(f"report written to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
