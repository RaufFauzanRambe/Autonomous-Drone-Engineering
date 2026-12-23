"""Human-readable rendering of telemetry system snapshots."""

from __future__ import annotations

from system_monitor import Severity, SystemSnapshot

SEVERITY_MARKER = {
    Severity.NOMINAL: "OK  ",
    Severity.DEGRADED: "WARN",
    Severity.CRITICAL: "CRIT",
    Severity.FAILURE: "FAIL",
}


def render_text(snapshot: SystemSnapshot, title: str = "ADE-450 status") -> str:
    """Render a snapshot as a fixed-width text report."""
    lines = [
        "=" * 48,
        f"{title:^48}",
        f"t = {snapshot.timestamp_s:.1f} s",
        "=" * 48,
    ]
    if not snapshot.components:
        lines.append("no components registered")
    for name in sorted(snapshot.components):
        component = snapshot.components[name]
        marker = SEVERITY_MARKER[component.severity]
        detail = f" - {component.detail}" if component.detail else ""
        lines.append(f"[{marker}] {name:<16}{detail}")
    lines.append("-" * 48)
    lines.append(f"overall: {snapshot.overall.name.lower()}")
    if snapshot.degraded_components:
        lines.append("attention: " + ", ".join(snapshot.degraded_components))
    lines.append("=" * 48)
    return "\n".join(lines)


def render_markdown(snapshot: SystemSnapshot, title: str = "ADE-450 status") -> str:
    """Render a snapshot as a Markdown table."""
    lines = [f"## {title}", "",
             f"_Snapshot time: {snapshot.timestamp_s:.1f} s - "
             f"overall: **{snapshot.overall.name.lower()}**_", "",
             "| Component | Severity | Detail |", "| --- | --- | --- |"]
    for name in sorted(snapshot.components):
        component = snapshot.components[name]
        lines.append(f"| {name} | {component.severity.name.lower()} | "
                     f"{component.detail or '-'} |")
    return "\n".join(lines)
