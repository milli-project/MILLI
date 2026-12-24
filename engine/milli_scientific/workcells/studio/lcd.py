"""Shared five digit, two decimal segment decoder for the scale."""


def segments(grams):
    if not -99.99 <= grams <= 999.99:
        return {f"LCD/{i}/6" for i in range(5)}
    display = f"{0.0 if abs(grams) < 0.005 else grams:6.2f}".replace(".", "")
    shapes = {
        " ": "",
        "-": "6",
        "0": "012345",
        "1": "12",
        "2": "01346",
        "3": "01236",
        "4": "1256",
        "5": "02356",
        "6": "023456",
        "7": "012",
        "8": "0123456",
        "9": "012356",
    }
    return {"LCD/dot"} | {f"LCD/{i}/{j}" for i, c in enumerate(display) for j in shapes[c]}
