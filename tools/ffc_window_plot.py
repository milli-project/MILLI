"""Draw the 24 matched trials in initial-error space without rendering a scene."""
import math

from PIL import Image, ImageDraw, ImageFont

from .check_ffc_window import WIDTHS


def draw_pairs(batches, interval, output):
    canvas = Image.new("RGB", (1560, 830), "white")
    draw = ImageDraw.Draw(canvas)
    ink, muted, grid = "#19344d", "#455e72", "#cad7e0"
    band, passed, failed = "#c5dff6", "#006953", "#b43720"

    def text(x, y, label, size=22, anchor="mm", color=ink):
        draw.text((x, y), label, fill=color, anchor=anchor, font=ImageFont.load_default(size))

    def mark(x, y, good):
        if good:
            draw.ellipse((x-7, y-7, x+7, y+7), fill=passed, outline="white", width=1)
        else:
            for i in (-6, 6):
                draw.line((x-6, y+i, x+6, y-i), fill=failed, width=4)

    mark(61, 42, True)
    text(83, 42, "Pass", anchor="lm")
    mark(198, 42, False)
    text(220, 42, "Fail", anchor="lm")
    draw.rectangle((320, 32, 352, 52), fill=band)
    text(363, 42, "Rigid sweep clears the side rails", anchor="lm")
    text(1515, 42, "Same 24 initial poses in all six panels", anchor="rm", color=muted)

    for j, width in enumerate(WIDTHS):
        x = 405 + j*449
        text(x, 105, f"{width:.2f} mm    /    {(6.57-width)*500:.0f} microns per side", 24)
        for i, batch in enumerate(("fixed", "floating")):
            y = 285 + i*300
            rows = [r for r in batches[batch]
                    if r["case"]["seed"] < 24 and r["case"]["spec"]["width"] == width]
            if len(rows) != 24:
                raise ValueError("Missing matched poses")
            if j == 0:
                text(92, y-21, ("Fixed", "Passive")[i], 25)
                text(92, y+21, "Yaw (°)", 21, color=muted)
            draw.rectangle((x-200, y-120, x+200, y+120), fill="#f6f9fb", outline=grid, width=2)
            for offset in range(-108, 109):
                left, right = interval(width, math.radians(-offset/240))
                if right > left:
                    draw.line((x+1000*left, y+offset, x+1000*right, y+offset), fill=band)
            for b in (-190, -100, 0, 100, 190):
                draw.line((x+b, y-120, x+b, y+120), fill=grid)
                if i == 1:
                    text(x+b, y+143, str(b), 20, color=muted)
            for h in (-108, 0, 108):
                draw.line((x-200, y+h, x+200, y+h), fill=grid)
            if j == 0:
                text(x-212, y-108, "+0.45", 18, "rm", muted)
                text(x-212, y+108, "-0.45", 18, "rm", muted)
            for row in rows:
                spec = row["case"]["spec"]
                mark(x+1000*spec["bias"], y-240*spec["yaw"], row["result"]["strict"])
            n = sum(r["result"]["strict"] for r in rows)
            text(x+194, y-139, f"{n} / 24", 20, "rm", muted)
    text(854, 789, "Initial lateral offset (microns)", 25)
    with output.open("xb") as f:
        canvas.save(f, "PNG", optimize=True)
