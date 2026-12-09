"""
Point list + Excel template for the reader mapping test (test404.py).

One "point" = one robot pose where the operator runs N manual tests.
Every point has a unique, sortable ID:

    R{reader_idx}P{pos_idx}-H{height_idx:02d}-SX{dx_mm}Y{dy_mm}
    e.g.  R0P0-H01-SX+10Y-05   (dx = +10 mm, dy = -5 mm)

    reader_idx : index of the reader in the JSON "list_readers" (stable, even with include_in_test filtering)
    pos_idx    : index of the position in the reader "list_position"
    height_idx : 0 = lowest height (Z_START), then +STEP_Z each level
    SX..Y..    : dx and dy of the point in mm (TOOL frame), signed, 2 digits
                 (one decimal if the step is not a whole number of mm, e.g. SX+02.5Y-07.5)

dx / dy / dz are given in mm, in the TOOL frame, relative to the JSON position
(dz = height above the reading position).

The same function generates the list used by the robot AND the Excel rows,
so the two always match.
"""

import csv
import math
from pathlib import Path

EPS = 1e-9


# --------------------------------------------------------------------------- #
#  Geometry
# --------------------------------------------------------------------------- #
def square_spiral(step_xy, max_x, max_y):
    """Grid points (ix, iy) inside |ix*step|<=max_x, |iy*step|<=max_y, in square-spiral order.

    Order: centre, then right, up, left x2, down x2, right x3, ... (counter-clockwise rings).
    Points outside the rectangle are skipped, so non-square areas also work.
    """
    if step_xy <= 0:
        return [(0, 0)]
    nx = int(math.floor(max_x / step_xy + EPS))
    ny = int(math.floor(max_y / step_xy + EPS))
    total = (2 * nx + 1) * (2 * ny + 1)

    pts = [(0, 0)]
    x = y = 0
    directions = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    leg, d = 1, 0
    while len(pts) < total:
        for _ in range(2):                      # each leg length is used twice
            dx, dy = directions[d % 4]
            for _ in range(leg):
                x += dx
                y += dy
                if abs(x) <= nx and abs(y) <= ny:
                    pts.append((x, y))
            d += 1
        leg += 1
    return pts


def height_levels(z_start, step_z, max_z):
    """Heights (m) from z_start to max_z included, every step_z."""
    if step_z <= 0:
        return [z_start]
    n = int(math.floor((max_z - z_start) / step_z + EPS))
    return [z_start + i * step_z for i in range(n + 1)]


def _mm(v):
    """Signed mm for the ID: +05, -10, or +02.5 when not a whole number."""
    v = round(v, 3)
    if abs(v - round(v)) < 1e-6:
        return f"{int(round(v)):+03d}"
    return f"{v:+05.1f}"


def point_id(reader_idx, pos_idx, height_idx, dx_mm, dy_mm):
    return f"R{reader_idx}P{pos_idx}-H{height_idx:02d}-SX{_mm(dx_mm)}Y{_mm(dy_mm)}"


def build_points(included_readers, step_xy, max_x, max_y, step_z, max_z, z_start=0.0):
    """included_readers: list of (reader_idx, Reader, raw_reader_dict).

    Returns the ordered list of points (dicts). Order = execution order:
    reader -> position -> height -> spiral.
    Keys starting with "_" are robot-only data (not exported).
    """
    spiral = square_spiral(step_xy, max_x, max_y)
    heights = height_levels(z_start, step_z, max_z)
    points = []
    for reader_idx, reader, raw in included_readers:
        for pos_idx, pos in enumerate(reader.positions):
            for h_idx, h in enumerate(heights):
                for s_idx, (ix, iy) in enumerate(spiral):
                    points.append({
                        "id": point_id(reader_idx, pos_idx, h_idx, ix * step_xy * 1000, iy * step_xy * 1000),
                        "reader_idx": reader_idx,
                        "reader_model": reader.reader_model,
                        "reader_name": reader.reader_name,
                        "reader_number": reader.reader_number,
                        "relay_number": raw.get("relay_number"),
                        "pos_idx": pos_idx,
                        "pos_label": pos.position_label,
                        "height_idx": h_idx,
                        "dz_mm": round(h * 1000, 3),
                        "spiral_idx": s_idx,
                        "ix": ix,
                        "iy": iy,
                        "dx_mm": round(ix * step_xy * 1000, 3),
                        "dy_mm": round(iy * step_xy * 1000, 3),
                        # robot-only
                        "_pos": pos,
                        "_raw": raw,
                        "_dx": ix * step_xy,
                        "_dy": iy * step_xy,
                        "_dz": h,
                    })
    return points


def describe(p):
    """One-line human readable description of a point (printed by the robot script)."""
    return (f"[{p['id']}]  reader #{p['reader_idx']} {p['reader_model']} ({p['reader_name']})"
            f" | pos {p['pos_idx']} '{p['pos_label']}'"
            f" | height H{p['height_idx']:02d} dz={p['dz_mm']:.1f} mm"
            f" | spiral S{p['spiral_idx']:03d} dx={p['dx_mm']:+.1f} mm dy={p['dy_mm']:+.1f} mm")


# --------------------------------------------------------------------------- #
#  Exports
# --------------------------------------------------------------------------- #
CSV_COLUMNS = ["id", "reader_idx", "reader_model", "reader_name", "pos_idx", "pos_label",
               "height_idx", "dz_mm", "spiral_idx", "dx_mm", "dy_mm"]


def write_points_csv(points, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(CSV_COLUMNS)
        for p in points:
            w.writerow([p[c] for c in CSV_COLUMNS])
    return path


def _sheet_name(text, used):
    bad = '[]:*?/\\'
    name = "".join("_" if c in bad else c for c in text)[:31]
    base, k = name, 1
    while name in used:
        k += 1
        name = f"{base[:28]}~{k}"
    used.add(name)
    return name


def build_excel(points, path, params, n_tests=20):
    """Excel template: Points (one row per point, operator fills 'Successes'),
    one heatmap sheet per reader/position (one grid per height), and a Summary."""
    from openpyxl import Workbook
    from openpyxl.formatting.rule import ColorScaleRule
    from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
    from openpyxl.utils import get_column_letter
    from openpyxl.worksheet.datavalidation import DataValidation

    bold = Font(bold=True)
    head_fill = PatternFill("solid", start_color="1F4E78")
    head_font = Font(bold=True, color="FFFFFF")
    input_fill = PatternFill("solid", start_color="FFF2CC")
    axis_fill = PatternFill("solid", start_color="D9E1F2")
    thin = Side(style="thin", color="BFBFBF")
    box = Border(left=thin, right=thin, top=thin, bottom=thin)
    center = Alignment(horizontal="center", vertical="center")

    def rate_scale():
        return ColorScaleRule(start_type="num", start_value=0, start_color="F8696B",
                              mid_type="num", mid_value=0.5, mid_color="FFEB84",
                              end_type="num", end_value=1, end_color="63BE7B")

    wb = Workbook()
    used = set()

    # ---------------- README ----------------
    ws = wb.active
    ws.title = _sheet_name("README", used)
    lines = [
        "Reader mapping test - results",
        "",
        "1. Fill ONLY the yellow column 'Successes' in the 'Points' sheet (number of successful tests out of 'Tests').",
        "2. The robot prints the point ID at each move: find that ID in column A (Ctrl+F) and type the result.",
        "3. The heatmap sheets (HM ...) and 'Summary' update by themselves (success rate, red 0% -> green 100%).",
        "",
        "Point ID format: R<reader>P<position>-H<height>-SX<dx>Y<dy>, e.g. R0P0-H01-SX+10Y-05",
        "  R = reader index in the JSON list_readers, P = position index in list_position",
        "  H = height level (00 = lowest), SX..Y.. = dx and dy of the point in mm (SX+00Y+00 = centre)",
        "  The 'Spiral idx' column gives the visiting order inside the spiral (0 = centre).",
        "dx, dy, dz are in mm in the TOOL frame, relative to the JSON position (dz = height above it).",
        "Heatmaps: rows = dx (+dx on top), columns = dy. Each grid = one height.",
        "",
        "Do not rename the 'Points' sheet or move its columns: the heatmaps read it by ID.",
    ]
    for i, t in enumerate(lines, 1):
        ws.cell(row=i, column=1, value=t)
    ws["A1"].font = Font(bold=True, size=14)
    ws.column_dimensions["A"].width = 110

    # ---------------- Params ----------------
    ws = wb.create_sheet(_sheet_name("Params", used))
    ws.append(["Parameter", "Value"])
    for c in ws[1]:
        c.font, c.fill = head_font, head_fill
    for k, v in params.items():
        ws.append([k, v])
    ws.append(["Tests per point", n_tests])
    ws.append(["Number of points", len(points)])
    ws.column_dimensions["A"].width = 28
    ws.column_dimensions["B"].width = 40

    # ---------------- Points ----------------
    ws = wb.create_sheet(_sheet_name("Points", used), 1)
    pts_name = ws.title
    headers = ["ID", "Reader #", "Reader model", "Reader name", "Pos #", "Position label",
               "Height idx", "dz (mm)", "Spiral idx", "dx (mm)", "dy (mm)",
               "Successes", "Tests", "Success rate", "Comment"]
    ws.append(headers)
    for c in ws[1]:
        c.font, c.fill, c.alignment = head_font, head_fill, center
    for r, p in enumerate(points, start=2):
        ws.append([p["id"], p["reader_idx"], p["reader_model"], p["reader_name"], p["pos_idx"],
                   p["pos_label"], p["height_idx"], p["dz_mm"], p["spiral_idx"], p["dx_mm"], p["dy_mm"],
                   None, n_tests, f'=IF(L{r}="","",L{r}/M{r})', None])
        ws.cell(row=r, column=12).fill = input_fill
        ws.cell(row=r, column=14).number_format = "0%"
    last = len(points) + 1
    widths = [16, 9, 16, 36, 7, 26, 10, 9, 10, 9, 9, 11, 7, 12, 30]
    for i, wdt in enumerate(widths, 1):
        ws.column_dimensions[get_column_letter(i)].width = wdt
    ws.freeze_panes = "B2"
    ws.auto_filter.ref = f"A1:O{last}"
    # "$M2" is relative to the row: each cell is checked against the 'Tests' cell of its own row
    dv = DataValidation(type="whole", operator="between", formula1="0", formula2="$M2",
                        allow_blank=True, showErrorMessage=True,
                        errorTitle="Invalid value", error="Successes must be a whole number between 0 and Tests")
    ws.add_data_validation(dv)
    dv.add(f"L2:L{last}")
    ws.conditional_formatting.add(f"N2:N{last}", rate_scale())

    # ---------------- Heatmaps ----------------
    groups = {}
    for p in points:
        groups.setdefault((p["reader_idx"], p["pos_idx"]), []).append(p)

    summary_rows = []
    for (r_idx, p_idx), gpts in groups.items():
        first = gpts[0]
        ws = wb.create_sheet(_sheet_name(f"HM R{r_idx}P{p_idx} {first['reader_model']}", used))
        ws["A1"] = (f"Reader #{r_idx} {first['reader_model']} ({first['reader_name']}) - "
                    f"position {p_idx} '{first['pos_label']}'")
        ws["A1"].font = Font(bold=True, size=13)
        ws["A2"] = "Success rate per point. Rows = dx (mm, +dx on top), columns = dy (mm), TOOL frame. Blank = not filled yet."

        # rows = dx (descending: +dx on top), columns = dy (ascending)
        row_ix = sorted({p["ix"] for p in gpts}, reverse=True)
        col_iy = sorted({p["iy"] for p in gpts})
        heights = sorted({p["height_idx"] for p in gpts})
        by_key = {(p["height_idx"], p["ix"], p["iy"]): p for p in gpts}

        row = 4
        for h in heights:
            hp = next(p for p in gpts if p["height_idx"] == h)
            ws.cell(row=row, column=1, value=f"Height H{h:02d} - dz = {hp['dz_mm']:.1f} mm").font = bold
            mean_cell = ws.cell(row=row, column=len(col_iy) + 3)
            row += 1
            ws.cell(row=row, column=1, value="dx \\ dy").font = bold
            ws.cell(row=row, column=1).fill = axis_fill
            for j, iy in enumerate(col_iy):
                c = ws.cell(row=row, column=2 + j, value=by_key[(h, row_ix[0], iy)]["dy_mm"])
                c.font, c.fill, c.alignment, c.border = bold, axis_fill, center, box
            grid_top = row + 1
            for i, ix in enumerate(row_ix):
                rr = grid_top + i
                c = ws.cell(row=rr, column=1, value=by_key[(h, ix, col_iy[0])]["dx_mm"])
                c.font, c.fill, c.alignment, c.border = bold, axis_fill, center, box
                for j, iy in enumerate(col_iy):
                    pid = by_key[(h, ix, iy)]["id"]
                    c = ws.cell(row=rr, column=2 + j,
                                value=f'=IFERROR(INDEX(\'{pts_name}\'!$N:$N,MATCH("{pid}",\'{pts_name}\'!$A:$A,0)),"")')
                    c.number_format = "0%"
                    c.alignment, c.border = center, box
            grid_bottom = grid_top + len(row_ix) - 1
            rng = f"B{grid_top}:{get_column_letter(1 + len(col_iy))}{grid_bottom}"
            ws.conditional_formatting.add(rng, rate_scale())
            mean_cell.value = f'=IFERROR("Mean: "&TEXT(AVERAGE({rng}),"0%"),"Mean: -")'
            mean_cell.font = bold
            summary_rows.append((r_idx, first["reader_model"], p_idx, first["pos_label"], h, hp["dz_mm"], len(row_ix) * len(col_iy)))
            row = grid_bottom + 3

        ws.column_dimensions["A"].width = 12
        for j in range(len(col_iy)):
            ws.column_dimensions[get_column_letter(2 + j)].width = 8

    # ---------------- Summary ----------------
    ws = wb.create_sheet(_sheet_name("Summary", used), 2)
    ws.append(["Reader #", "Reader model", "Pos #", "Position label", "Height idx", "dz (mm)",
               "Points", "Filled", "Mean success rate", "Min", "Max"])
    for c in ws[1]:
        c.font, c.fill, c.alignment = head_font, head_fill, center
    P = f"'{pts_name}'!"
    for i, (r_idx, model, p_idx, label, h, dz, n) in enumerate(summary_rows, start=2):
        crit = f'{P}$B:$B,A{i},{P}$E:$E,C{i},{P}$G:$G,E{i}'
        ws.append([r_idx, model, p_idx, label, h, dz, n,
                   f'=COUNTIFS({crit},{P}$L:$L,"<>")',
                   f'=IFERROR(AVERAGEIFS({P}$N:$N,{crit}),"")',
                   f'=IF(H{i}=0,"",_xlfn.MINIFS({P}$N:$N,{crit}))',
                   f'=IF(H{i}=0,"",_xlfn.MAXIFS({P}$N:$N,{crit}))'])
        for col in (9, 10, 11):
            ws.cell(row=i, column=col).number_format = "0%"
    if summary_rows:
        ws.conditional_formatting.add(f"I2:K{len(summary_rows) + 1}", rate_scale())
    for i, wdt in enumerate([9, 16, 7, 26, 10, 9, 8, 8, 18, 8, 8], 1):
        ws.column_dimensions[get_column_letter(i)].width = wdt
    ws.freeze_panes = "A2"

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    wb.save(path)
    return path
