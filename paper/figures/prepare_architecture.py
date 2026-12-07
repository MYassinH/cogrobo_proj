#!/usr/bin/env python3
"""Draw the report's architecture as a vector figure with two control modes."""
from pathlib import Path
import subprocess

from reportlab.pdfgen.canvas import Canvas


ROOT = Path(__file__).resolve().parents[1]
WIDTH, HEIGHT = 1170, 534
INK, MUTED = "#173858", "#567393"


def main():
    output = ROOT / "figures/architecture.pdf"
    canvas = Canvas(str(output), pagesize=(WIDTH, HEIGHT), invariant=1)
    canvas.setTitle("Perception, guidance, and robot architecture: Assisted and Manual")
    canvas.setAuthor("Cogrobo Project")

    def text(x, y, value, size=11, bold=False, colour=INK, centred=True):
        canvas.setFillColor(colour)
        canvas.setFont("Helvetica-Bold" if bold else "Helvetica", size)
        draw = canvas.drawCentredString if centred else canvas.drawString
        draw(x, HEIGHT - y, value)

    def box(x, y, width, height, stroke, fill="#ffffff"):
        canvas.setLineWidth(1.2)
        canvas.setStrokeColor(stroke)
        canvas.setFillColor(fill)
        canvas.roundRect(x, HEIGHT - y - height, width, height, 9, stroke=1, fill=1)

    def arrow(points, colour="#6383a3", dashed=False):
        canvas.setStrokeColor(colour)
        canvas.setFillColor(colour)
        canvas.setLineWidth(1.3)
        canvas.setDash(2, 2) if dashed else canvas.setDash()
        path = canvas.beginPath()
        path.moveTo(points[0][0], HEIGHT - points[0][1])
        for x, y in points[1:]:
            path.lineTo(x, HEIGHT - y)
        canvas.drawPath(path)
        canvas.setDash()
        (x0, y0), (x1, y1) = points[-2:]
        dx, dy = x1 - x0, y1 - y0
        length = (dx * dx + dy * dy) ** 0.5
        ux, uy = dx / length, dy / length
        head = canvas.beginPath()
        head.moveTo(x1, HEIGHT - y1)
        head.lineTo(x1 - 6 * ux + 2.5 * uy, HEIGHT - (y1 - 6 * uy - 2.5 * ux))
        head.lineTo(x1 - 6 * ux - 2.5 * uy, HEIGHT - (y1 - 6 * uy + 2.5 * ux))
        head.close()
        canvas.drawPath(head, stroke=0, fill=1)

    for x, title, stroke, fill in [
        (18, "1  PERCEPTION", "#aacdf5", "#f0f6fd"),
        (424, "2  GUIDANCE", "#b5dfc6", "#f0f8f3"),
        (830, "3  ROBOT", "#f0cda2", "#fdf8f0"),
    ]:
        box(x, 6, 321, 365, stroke, fill)
        text(x + 16, 33, title, 15, True, centred=False)

    nodes = [
        (31, 58, "RGB-D Camera (12 Hz)", "Color - Depth - Calibration", "#81b5ef"),
        (31, 147, "Flower Detection (10 Hz)", "Position and normal in camera frame", "#81b5ef"),
        (31, 236, "Flower Tracking", "World-frame positions and IDs", "#81b5ef"),
        (438, 58, "Target Selection", "Select a flower", "#85c49e"),
        (438, 175, "Motion Control (20 Hz)", "Manual - Assisted", "#85c49e"),
        (844, 58, "Safety and Motion Execution", "MoveIt / Servo", "#e7ad60"),
        (844, 147, "TIAGo and Tool", "Gazebo simulation", "#e7ad60"),
        (844, 236, "Robot State and TF", "Joint states and localization", "#e7ad60"),
        (438, 453, "Operator", "Touch X", "#af8bdf"),
        (844, 453, "Quest 3", "Visualization", "#af8bdf"),
    ]
    for x, y, title, subtitle, colour in nodes:
        box(x, y, 294, 63, colour)
        text(x + 147, y + 27, title, 13.5, True)
        text(x + 147, y + 47, subtitle, 10.5, colour=MUTED)

    arrow([(178, 121), (178, 147)])
    arrow([(178, 210), (178, 236)])
    arrow([(325, 268), (378, 268), (378, 90), (438, 90)])
    arrow([(585, 121), (585, 175)])
    arrow([(732, 207), (780, 207), (780, 90), (844, 90)])
    arrow([(991, 121), (991, 147)])
    arrow([(991, 210), (991, 236)])
    arrow([(844, 267), (803, 267), (803, 223), (732, 223)])
    arrow([(844, 281), (803, 281), (803, 393), (359, 393), (359, 282), (325, 282)])
    purple = "#9268bd"
    arrow([(513, 453), (513, 324), (549, 324), (549, 238)], purple)
    arrow([(620, 238), (620, 338), (659, 338), (659, 453)], purple)
    arrow([(991, 299), (991, 453)], purple)
    arrow([(325, 254), (350, 254), (350, 425), (968, 425), (968, 453)], purple, True)
    arrow([(669, 121), (669, 134), (752, 134), (752, 441), (1006, 441), (1006, 453)], purple, True)
    for x, y, value in [
        (774, 254, "Tool pose"),
        (579, 396, "Camera-to-world transform"),
        (488, 420, "Commands"),
        (682, 420, "Haptic guidance"),
        (843, 426, "Flowers"),
        (799, 442, "Selected target"),
    ]:
        # Small white backgrounds keep wire labels legible at report size.
        canvas.setFont("Helvetica", 9)
        width = canvas.stringWidth(value, "Helvetica", 9)
        canvas.setFillColor("#ffffff")
        canvas.rect(x - width / 2 - 2, HEIGHT - y - 2, width + 4, 12, fill=1, stroke=0)
        text(x, y, value, 9, colour=MUTED)

    canvas.save()
    subprocess.run([
        "pdftoppm", "-singlefile", "-scale-to-x", str(WIDTH),
        "-scale-to-y", str(HEIGHT), "-png", str(output), str(ROOT / "arch"),
    ], check=True)
    print(f"Prepared {output} and {ROOT / 'arch.png'}")


if __name__ == "__main__":
    main()
