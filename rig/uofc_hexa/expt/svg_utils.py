"""Shared SVG-only figure saving helper with dense-plot size/point-count warnings.

All saved plots in `uofc_hexa` must be vector `.svg` (never `.png`). Because 1 kHz recordings can
produce huge SVG files if hundreds of thousands of raw vertices are emitted, `save_svg()` counts
total plotted vertices and checks output file size, printing a clear user-facing warning whenever
a figure exceeds reasonable SVG thresholds.
"""
from __future__ import annotations

from pathlib import Path
import sys
from typing import Any

DEFAULT_MAX_SVG_POINTS = 50_000
DEFAULT_MAX_SVG_MB = 3.0


def count_figure_points(fig: Any) -> int:
    """Count approximate plotted data vertices across all axes of a Matplotlib figure."""
    total = 0
    for ax in getattr(fig, "axes", ()):
        for line in ax.get_lines():
            try:
                xdata = line.get_xdata(orig=False)
                total += len(xdata)
            except Exception:
                pass
        for col in getattr(ax, "collections", ()):
            try:
                offs = col.get_offsets()
                if offs is not None:
                    total += len(offs)
            except Exception:
                pass
            try:
                for path in col.get_paths():
                    total += len(path.vertices)
            except Exception:
                pass
    return int(total)


def ensure_svg_path(path: str | Path) -> Path:
    """Ensure output path uses `.svg` extension (replacing `.png` or adding `.svg` if missing)."""
    p = Path(path)
    if p.suffix.lower() != ".svg":
        return p.with_suffix(".svg")
    return p


def save_svg(
    fig: Any,
    out_path: str | Path,
    *,
    max_points_warn: int = DEFAULT_MAX_SVG_POINTS,
    max_mb_warn: float = DEFAULT_MAX_SVG_MB,
    warn_stream: Any = None,
) -> tuple[Path, str | None]:
    """Save a Matplotlib figure strictly as `.svg` and flag overly dense SVGs.

    Returns `(saved_path, warning_message_or_None)`.
    """
    orig = Path(out_path)
    out = ensure_svg_path(orig)
    stream = sys.stderr if warn_stream is None else warn_stream
    if orig.suffix.lower() == ".png":
        print(f"Note: PNG output disabled by workspace rule; saving vector SVG instead: {out}", file=stream)

    out.parent.mkdir(parents=True, exist_ok=True)
    n_pts = count_figure_points(fig)
    fig.savefig(out, format="svg")
    size_mb = out.stat().st_size / (1024.0 * 1024.0) if out.is_file() else 0.0

    warning: str | None = None
    if n_pts > max_points_warn or size_mb > max_mb_warn:
        warning = (
            f"WARNING: {out.name} has {n_pts:,} plotted points ({size_mb:.2f} MB) — "
            f"too many points for a reasonably-sized SVG (limits: {max_points_warn:,} pts / {max_mb_warn:g} MB). "
            f"Consider downsampling/decimating traces."
        )
        print(warning, file=stream)
    return out, warning
