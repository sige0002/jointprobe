import json
from importlib.resources import files


def render(*cases):
    """Return a self-contained, offline viewer with no external assets."""
    if not cases:
        raise ValueError("At least one comparison is required")
    return _render("view.html", cases)


def render_audit(*reports):
    """Render pair reports as an offline comparison matrix."""
    if not reports:
        raise ValueError("At least one audit report is required")
    return _render("audit.html", reports)


def _render(name, cases):
    template = files("jointprobe").joinpath(name).read_text(encoding="utf8")
    encoded = json.dumps({"cases": cases}, allow_nan=False, separators=(",", ":"))
    for char in "<>&":
        encoded = encoded.replace(char, f"\\u{ord(char):04x}")
    return template.replace("__JOINTPROBE_DATA__", encoded)
