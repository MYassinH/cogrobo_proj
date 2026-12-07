#!/usr/bin/env python3
"""Prepare recorded scientific plots with reproducible vector annotations.

Original JPEGs and their recorded curves are retained. PDF clipping removes
footers; vector overlays correct reference lines. The Manual Y axis is extended
at its original scale to show an independently saved camera estimate.
"""
import hashlib
import json
import argparse
from pathlib import Path
from statistics import median
import subprocess

from PIL import Image
from reportlab.pdfgen.canvas import Canvas

ROOT = Path(__file__).resolve().parent
FLOWER = (0.13793341464200526, 1.3719671471581107, 0.6881808873032415)
RED = "#be3037"
PHASE_COLORS = {
    "waiting": "#e8d8f4",
    "automatic": "#cbe5fa",
    "haptic": "#fde0b0",
    "assisted": "#ceebd8",
}
PHASE_LABELS = {
    "waiting": "Waiting / planning",
    "automatic": "Automatic approach",
    "haptic": "Haptic control",
    "assisted": "PC Assisted input",
}
PLOTS = (
    ("Assisted mode position.jpg", "assisted_position", None),
    ("Manual plot.jpg", "manual_position", 750),
    ("Force plot.jpg", "assisted_force_run", 750),
    ("Assisted mode alignment.jpg", "assisted_normal_alignment", None),
)


def rectangle(canvas, x, y, width, height, color="white"):
    canvas.setFillColor(color)
    canvas.rect(x, y, width, height, stroke=0, fill=1)


def line(canvas, x0, y0, x1, y1, color, width=1, dash=()):
    canvas.setStrokeColor(color)
    canvas.setLineWidth(width)
    canvas.setDash(dash)
    canvas.line(x0, y0, x1, y1)
    canvas.setDash()


def label(canvas, x, y, text, size=10, color=RED, align="left"):
    # Drawing coordinates below use source-image pixels, with y increasing down.
    canvas.saveState()
    canvas.translate(x, y)
    canvas.scale(1, -1)
    canvas.setFillColor(color)
    canvas.setFont("Helvetica", size)
    if align == "right":
        canvas.drawRightString(0, 0, text)
    elif align == "center":
        canvas.drawCentredString(0, 0, text)
    else:
        canvas.drawString(0, 0, text)
    canvas.restoreState()


def draw_slice(canvas, source, width, height, top, bottom, offset=0, left=0):
    canvas.saveState()
    path = canvas.beginPath()
    path.rect(left, top + offset, width-left, bottom - top)
    canvas.clipPath(path, stroke=0, fill=0)
    # Cancel the image-coordinate reflection for the JPEG itself.
    canvas.saveState()
    canvas.translate(0, height + offset)
    canvas.scale(1, -1)
    canvas.drawImage(str(source), 0, 0, width=width, height=height)
    canvas.restoreState()
    canvas.restoreState()


def reference(canvas, left, right, y, text_x, text_y, axis, value):
    line(canvas, left, y, right, y, RED, 1.25, (7, 5))
    label(canvas, text_x, text_y, f"Flower {axis}: {value:.5f} m")


def annotate_assisted(canvas):
    label(canvas, 480, 68,
          "Red dashed: flower centre (old camera estimate; gazebo_world, metres)",
          size=11, align="center")
    # Calibrated against the original labelled ticks; axes and curves unchanged.
    # X: 0.20 at y=105, 0.05 at y=216; Y: 1.55 at 304, 1.40 at 410;
    # Z: 0.85 at 495, 0.70 at 632. Rounded pixels limit placement precision.
    ys = (105 + (0.20-FLOWER[0])*740,
          304 + (1.55-FLOWER[1])*(106/.15),
          495 + (0.85-FLOWER[2])*(137/.15))
    for axis, value, y, text_y in zip("XYZ", FLOWER, ys, (169, 419, 636)):
        reference(canvas, 116, 930, y, 140, text_y, axis, value)


def phase_spans(source, stem):
    """Read phase colours from the screenshot; do not infer robot measurements.

    Medians exclude sparse curve pixels; a seven-column vote suppresses grid
    and JPEG noise. Short recorded interruptions shared by both plots remain.
    Boundaries retain the screenshot's approximately one-pixel precision.
    """
    if stem == "assisted_position":
        left, right = 131, 916
        rows = (88, 90, 115, 125, 160, 190, 235, 240)
    else:
        left, right = 62, 828
        rows = (76, 80, 85, 120, 130, 170, 200, 250, 300, 350, 430)
    with Image.open(source) as original:
        phases = []
        for x in range(left, right):
            r, g, b = (median(original.getpixel((x, y))[c] for y in rows)
                       for c in range(3))
            if b-r > 7:
                phase = "automatic"
            elif r-b > 10:
                phase = "haptic"
            else:
                phase = "assisted" if (r+g+b)/3 > 241.2 else "waiting"
            phases.append(phase)
    smooth = []
    for i in range(len(phases)):
        local = phases[max(0, i-3):i+4]
        smooth.append(max(PHASE_LABELS, key=local.count))
    spans = []
    for i, phase in enumerate(smooth):
        if not spans or spans[-1]["phase"] != phase:
            spans.append({"left_px": left+i, "right_px": left+i+1, "phase": phase})
        else:
            spans[-1]["right_px"] = left+i+1
    return spans


def recolor_phases(canvas, spans, panels):
    # Darken replaces the light background colours while retaining dark trace,
    # reference, grid and text strokes. The curves are never regenerated.
    canvas.saveState()
    canvas.setBlendMode("Darken")
    for top, bottom in panels:
        for span in spans:
            rectangle(canvas, span["left_px"], top,
                      span["right_px"]-span["left_px"], bottom-top,
                      PHASE_COLORS[span["phase"]])
    canvas.restoreState()


def position_phase_key(canvas):
    for x, phase in zip((137, 291, 456, 589), PHASE_LABELS):
        rectangle(canvas, x, 41, 23, 8, PHASE_COLORS[phase])


def alignment_phase_key(canvas):
    for x, phase in zip((69, 263, 457, 637), PHASE_LABELS):
        rectangle(canvas, x, 64, 22, 9, PHASE_COLORS[phase])
        label(canvas, x+30, 73, PHASE_LABELS[phase], 10.5, "#263445")


def clean_alignment_margin(canvas, offset):
    # The source has a desktop-window shadow across the left margin. Clear
    # only that margin and replace its tick labels; the plot begins at x=46.
    # Overpaint beyond the page edge to avoid a PDF interpolation hairline
    # from the underlying JPEG shadow when the figure is scaled in LaTeX.
    rectangle(canvas, -2, -2, 42, 491+offset)
    for value in range(0, 101, 20):
        y = 405 - value*3.10 + offset
        label(canvas, 37, y+4, str(value), 12, "black", "right")


def neutralize_force_background(canvas):
    # White-balance only the four plotting interiors. PDF ColorDodge divides
    # each backdrop channel by the chosen pale-background level, clipping the
    # blue fill to white while retaining curve geometry and dark references.
    # No samples are traced, interpolated or reconstructed.
    canvas.saveState()
    canvas.setBlendMode("ColorDodge")
    canvas.setFillColorRGB(1-220/255, 1-230/255, 1-244/255)
    for top, bottom in ((82, 212), (243, 374), (405, 535), (567, 697)):
        canvas.rect(129, top, 796, bottom-top, stroke=0, fill=1)
    canvas.restoreState()
    # Restore subtle neutral grid lines after white-balancing the background.
    # Darken retains the darker recorded curves at all grid intersections.
    canvas.saveState()
    canvas.setBlendMode("Darken")
    panels = ((82, 212, (107, 145, 184)),
              (243, 374, (257, 293, 328, 363)),
              (405, 535, (409, 455, 502)),
              (567, 697, (624, 685)))
    for top, bottom, ys in panels:
        for x in (144, 289, 433, 578, 723, 868):
            line(canvas, x, top, x, bottom, "#e0e4e9", .6)
        for y in ys:
            line(canvas, 129, y, 925, y, "#e0e4e9", .6)
    canvas.restoreState()


def remove_manual_reference(canvas, y, keep=None):
    # Cover only the reference-line strip. Preserve the original coloured curve
    # where the Y trace crosses that strip; no curve interpolation is performed.
    segments = ((133, 929),) if keep is None else ((133, keep[0]), (keep[1], 929))
    for left, right in segments:
        rectangle(canvas, left, y-3.5, right-left, 7)
    for x in (148, 314, 479, 645, 811):
        if keep is None or not keep[0] <= x <= keep[1]:
            line(canvas, x, y-3.5, x, y+3.5, "#d3d3d3", .6)


def annotate_manual(canvas):
    rectangle(canvas, 65, 31, 850, 28)
    label(canvas, 479, 49,
          "Red dashed: flower centre (old camera estimate) | XYZ = 0.13793 / 1.37197 / 0.68818 m",
          size=11, align="center")
    remove_manual_reference(canvas, 103)
    remove_manual_reference(canvas, 386, keep=(786, 806))
    # Remove neutral-colour dash remnants at the Y crossing. Coloured pixels
    # of the recorded green curve are kept; no curve points are reconstructed.
    with Image.open(ROOT / "source" / "Manual plot.jpg") as original:
        for y in range(382, 390):
            for x in range(786, 806):
                rgb = original.getpixel((x, y))
                if max(rgb)-min(rgb) < 23 and min(rgb) < 240:
                    rectangle(canvas, x, y, 1, 1)
    remove_manual_reference(canvas, 541+86)
    # The Y panel is extended downwards by 86 px, at the original 4250 px/m.
    # The complete original Z panel and time label are translated by 86 px.
    rectangle(canvas, 133, 482, 796, 4)
    for x in (148, 314, 479, 645, 811):
        line(canvas, x, 482, x, 569, "#d3d3d3", .6)
    for value in (1.38, 1.37):
        y = 420 + (1.40-value)*4250
        line(canvas, 133, y, 929, y, "#d3d3d3", .6)
        line(canvas, 128, y, 132, y, "black", .8)
        label(canvas, 123, y+4, f"{value:.2f}", 13, "black", "right")
    line(canvas, 132, 482, 132, 569, "black", .8)
    line(canvas, 930, 482, 930, 569, "black", .8)
    line(canvas, 132, 569, 930, 569, "black", .8)
    ys = (233 + (.10-FLOWER[0])*726,
          420 + (1.40-FLOWER[1])*4250,
          670 + (.70-FLOWER[2])*690 + 86)
    for axis, value, y in zip("XYZ", FLOWER, ys):
        reference(canvas, 133, 929, y, 600 if axis == "Z" else 164, y-7, axis, value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--only", action="append", choices=[p[1] for p in PLOTS],
                        help="Regenerate only these plots; retain other provenance entries")
    selected = parser.parse_args().only
    manifest = ROOT / "figure-provenance.json"
    previous = json.loads(manifest.read_text()) if manifest.exists() else {}
    provenance = {"source_archive": "Untitled_Message.zip", "figures": [],
                  "flower_reference": {"coordinates_m": FLOWER,
                    "frame": "gazebo_world",
                    "source": "/home/myassin/cogrobo_proj/strawberry_sim_ws/run/vision-integration-result.json",
                    "note": "Old camera estimate, not recovered from these screenshot runs"},
                  "annotation_accuracy": "Reference lines positioned from labelled raster ticks (approximately one source pixel)",
                  "phase_palette": {p: {"label": PHASE_LABELS[p], "color": color}
                                    for p, color in PHASE_COLORS.items()}}
    for filename, stem, bottom in PLOTS:
        if selected and stem not in selected:
            saved = next((p for p in previous.get("figures", []) if p["pdf"] == stem+".pdf"), None)
            if saved:
                provenance["figures"].append(saved)
            continue
        source = ROOT / "source" / filename
        with Image.open(source) as image:
            width, height = image.size
        visible_height = height if bottom is None else bottom
        if not 0 < visible_height <= height:
            raise ValueError(f"Invalid crop for {filename}")
        scale = 0.5  # Two source pixels per PDF point; previews use 144 dpi.
        extension = 86 if stem == "manual_position" else 0
        if stem == "assisted_normal_alignment":
            extension = 24  # Space for the same four-phase key as the XYZ plot.
        output_height = visible_height + extension
        spans = (phase_spans(source, stem)
                 if stem in ("assisted_position", "assisted_normal_alignment") else [])
        pdf = ROOT / f"{stem}.pdf"
        canvas = Canvas(str(pdf), pagesize=(width * scale, output_height * scale))
        canvas.setTitle(stem.replace("_", " ").title())
        canvas.setSubject("Original recorded curves with documented reference annotations")
        canvas.translate(0, output_height*scale)
        canvas.scale(scale, -scale)
        if stem == "manual_position":
            draw_slice(canvas, source, width, height, 0, 484)
            draw_slice(canvas, source, width, height, 484, visible_height, extension)
            annotate_manual(canvas)
        elif stem == "assisted_normal_alignment":
            draw_slice(canvas, source, width, height, 0, 54, left=40)
            draw_slice(canvas, source, width, height, 54, visible_height, extension, left=40)
            clean_alignment_margin(canvas, extension)
            recolor_phases(canvas, spans, ((73+extension, 441+extension),))
            alignment_phase_key(canvas)
        else:
            draw_slice(canvas, source, width, height, 0, visible_height)
            if stem == "assisted_position":
                recolor_phases(canvas, spans, ((83, 245), (282, 445), (482, 644)))
                position_phase_key(canvas)
                annotate_assisted(canvas)
            elif stem == "assisted_force_run":
                neutralize_force_background(canvas)
        canvas.showPage()
        canvas.save()
        subprocess.run(["pdftoppm", "-f", "1", "-singlefile", "-r", "144",
                        "-png", str(pdf), str(ROOT / stem)], check=True)
        provenance["figures"].append({
            "source": f"source/{filename}",
            "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
            "source_dimensions_px": [width, height],
            "visible_rectangle_px": [0, 0, width, visible_height],
            "removed_bottom_px": height - visible_height,
            "inserted_height_px": extension,
            "pdf": pdf.name,
            "web_preview": f"{stem}.png",
            "data_edits": False,
            "presentation_edits": (["distinct phase colours; original recorded phase boundaries retained",
                                    "shared four-phase legend"]
                                   if spans else []) +
                                  (["removed left-margin window shadow; reset Y tick labels",
                                    "inserted 24 pixels above plot for legend"]
                                   if stem == "assisted_normal_alignment" else []) +
                                  (["neutralized blue fill to white inside all four force panels; curve geometry retained"]
                                   if stem == "assisted_force_run" else []),
            "phase_spans_source_pixels": spans,
            "reference_edits": (["added red old-camera flower-centre references; retained black approach references"]
                                if stem == "assisted_position" else
                                ["removed black approach references", "added red old-camera flower-centre references",
                                 "extended Y axis at its original scale; translated Z panel down 86 pixels"]
                                if stem == "manual_position" else []),
        })
        print(f"Prepared {stem}: {width} x {output_height} output pixels; "
              f"removed {height - visible_height} footer pixels.")
    (ROOT / "figure-provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")


if __name__ == "__main__":
    main()
