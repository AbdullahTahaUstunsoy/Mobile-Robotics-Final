"""Build docs/report/report.html and report.pdf (needs google-chrome or chromium).

    python3 docs/report/build_report.py

Fill in the student numbers in MEMBERS first. The PDF for CANVAS must be named
student1ID_student2ID_student3ID.pdf.
"""

import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MEMBERS = [
    ("Abdullah Taha Üstünsoy", "[student number]"),
    ("Batuhan Akın", "[student number]"),
    ("Meriç Şenduran", "[student number]"),
]
GREEN = "#2f7a3e"


def box(x, y, w, h, name, text="", dark=False):
    fill, ink = ("#17301f", "#ffffff") if dark else ("#ffffff", "#17301f")
    middle = x + w / 2
    first = y + h / 2 + (-3 if text else 5)
    out = f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="5" fill="{fill}" stroke="{GREEN}"/>'
    out += f'<text x="{middle}" y="{first}" fill="{ink}" font-weight="600">{name}</text>'
    if text:
        out += f'<text x="{middle}" y="{first + 17}" fill="{ink}" font-size="12">{text}</text>'
    return out


def arrow(points, label="", at=None):
    path = " ".join(f"{x},{y}" for x, y in points)
    out = f'<polyline points="{path}" fill="none" stroke="{GREEN}" stroke-width="1.6" '
    out += 'marker-end="url(#a)"/>'
    if label:
        (x1, y1), (x2, _) = points[0], points[-1]
        x, y = at or ((x1 + x2) / 2, y1 - 7)
        out += f'<text x="{x}" y="{y}" fill="#a81f30" font-size="12">{label}</text>'
    return out


def svg(width, height, content):
    marker = '<defs><marker id="a" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" '
    marker += (
        f'markerHeight="7" orient="auto"><path d="M0 0L8 4L0 8Z" fill="{GREEN}"/></marker></defs>'
    )
    return (
        f'<svg viewBox="0 0 {width} {height}" text-anchor="middle" font-size="14" '
        f'font-family="Arial, sans-serif">{marker}{content}</svg>'
    )


def system_diagram():
    c = box(2, 2, 120, 376, "Gazebo", "ros_gz_bridge", True)
    for x, y, name, text in (
        (250, 2, "laser_filters", "drops mast and crate"),
        (250, 102, "robot_localization", "EKF: odometry + IMU"),
        (250, 202, "apple_detector", "ripe / unripe"),
        (250, 302, "crate_weight", "load in kg"),
        (540, 2, "map_server + AMCL", "saved map"),
        (540, 102, "Nav2", "planner, controller, BT"),
        (540, 202, "harvest", "tree → crate → table"),
        (830, 2, "battery", "virtual battery"),
    ):
        c += box(x, y, 155, 76, name, text)
    c += box(830, 102, 155, 276, "mission", "state machine", True)
    c += arrow([(122, 40), (250, 40)], "/scan")
    c += arrow([(122, 140), (250, 140)], "/odom, /imu")
    c += arrow([(122, 240), (250, 240)], "/camera/image_raw")
    c += arrow([(122, 340), (250, 340)], "/crate/wrench")
    c += arrow([(405, 40), (540, 40)], "/scan_filtered")
    c += arrow([(405, 140), (540, 140)], "odom TF")
    c += arrow([(405, 240), (540, 240)], "/apple_detected")
    c += arrow([(617, 78), (617, 102)], "map → odom TF", (672, 95))
    c += arrow([(830, 140), (695, 140)], "NavigateToPose")
    c += arrow([(695, 240), (830, 240)], "/harvest/status")
    c += arrow([(405, 340), (830, 340)], "/crate/full")
    c += arrow([(907, 78), (907, 102)], "/battery_state", (952, 95))
    c += arrow([(617, 178), (617, 190), (122, 190)], "/cmd_vel", (470, 186))
    return svg(990, 380, c)


def tf_diagram():
    c = "".join(
        box(x, 2, 150, 40, name, dark=name == "map")
        for x, name in ((2, "map"), (282, "odom"), (562, "base_footprint"), (842, "base_link"))
    )
    for x, who in ((152, "AMCL / slam_toolbox"), (432, "EKF"), (712, "URDF (static)")):
        c += arrow([(x, 22), (x + 130, 22)], who)
    names = [
        "lidar_link",
        "imu_link",
        "camera_link",
        "bumper_link",
        "camera_mast",
        "chassis",
        "wheels",
    ]
    for i, name in enumerate(names):
        x = 2 + i * 145
        c += arrow([(917, 42), (917, 70), (x + 60, 70), (x + 60, 96)])
        c += box(x, 96, 120, 36, name)
    c += arrow([(352, 132), (352, 156)]) + box(272, 156, 160, 36, "camera_optical_link")
    c += arrow([(787, 132), (787, 156)]) + box(727, 156, 120, 36, "crate_link")
    return svg(994, 196, c)


def table(rows):
    out = "<table>"
    for i, row in enumerate(rows):
        tag = "td" if i else "th"
        out += "<tr>" + "".join(f"<{tag}>{cell}</{tag}>" for cell in row) + "</tr>"
    return out + "</table>"


def main():
    template = (HERE / "report.template.html").read_text()
    names = {"system_diagram": system_diagram(), "tf_diagram": tf_diagram()}
    names["members"] = table([("Name", "Student number"), *MEMBERS])
    for key, value in names.items():
        template = template.replace("{{" + key + "}}", value)
    html = HERE / "report.html"
    html.write_text(template)
    browser = shutil.which("google-chrome") or shutil.which("chromium")
    if browser is None:
        sys.exit(f"Wrote {html}; open it in a browser and print it to PDF")
    pdf = HERE / "report.pdf"
    subprocess.run(
        [browser, "--headless", "--disable-gpu", "--no-pdf-header-footer"]
        + [f"--print-to-pdf={pdf}", html.as_uri()],
        check=True,
        capture_output=True,
        timeout=60,
    )
    print(f"Wrote {pdf}")
    if any("[" in number for _, number in MEMBERS):
        print("Student numbers are still missing in MEMBERS")


if __name__ == "__main__":
    main()
