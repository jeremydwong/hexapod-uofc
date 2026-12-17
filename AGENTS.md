# Workspace Rules

## Figures and Plots: SVG Only (Never PNG)

- **Always save plots and figures as vector `.svg` — NEVER `.png`.**
  - This applies to all generated figures, calibration plots, session reports, diagnostic plots, trial reviewer exports, and ad-hoc analysis scripts.
  - The only acceptable exception is an internal GUI toolkit memory buffer that never writes a file to disk (e.g., Tkinter `PhotoImage` preview rendering in `builder.py`, which cannot natively decode SVG).
- **Flag overly dense SVGs to the user:**
  - Before or when saving an `.svg`, check the total plotted data point count and resulting file size (e.g., via `uofc_hexa.expt.svg_utils.save_svg`, default thresholds `> 50,000` plotted points or `> 3.0 MB`).
  - If a figure has too many points for a reasonably-sized `.svg` file, **explicitly flag it to the user with a clear message** reporting the point count and file size, and suggest/apply downsampling or decimation rather than silently writing a bloated `.svg` or falling back to `.png`.
- **HTML reports:** embed figures as `data:image/svg+xml;base64,...` (or inline SVG), never `data:image/png;base64,...`.
