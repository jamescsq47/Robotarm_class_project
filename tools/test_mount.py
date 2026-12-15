"""Build test inputs from independent simulated sensors. Never writes live calibration."""
from math import radians, sin, cos
from pathlib import Path
import sys
from calibrate_mount import add, sub, dot, cross, scale, headers, parse, car_fit


def orientation(h, pitch, roll):
    """Forward, left and up body axes in the room. Heading increases clockwise."""
    h, pitch, roll = map(radians, (h, pitch, roll))
    f = [cos(h)*cos(pitch), -sin(h)*cos(pitch), -sin(pitch)]
    y = [sin(h), cos(h), 0]
    left = add(scale(y, cos(roll)), scale(cross(f, y), sin(roll)))
    return [f, left, cross(f, left)]


def project(axes, field):
    return [dot(a, field) for a in axes]


def simulated(h, pitch=0, roll=0, device="wand"):
    axes = orientation(h, pitch, roll)
    m = project(axes, [17, -13, -39])
    if device == "car":
        return add(project(orientation(59, -41, 169), m), [4, -11, 3])
    a = project(axes, [0, 0, 1])
    return (add(project(orientation(111, -17, 137), m), [-9, 6, 14])
            + project(orientation(-34, 18, 75), a))


def generate(out):
    assert parse("car", "DATA MAG addr=0x13 age_ms=13 field_nt=1234,-500,7000 heading_cdeg=-1") == [1.234,-.5,7.]
    assert parse("wand", "ACC_G 0 0 -1 MAG_UT 12 2 -39") == [12, 2, -39, 0, 0, -1]
    q = range(0, 360, 90)
    car = [simulated(h, device="car") for h in q]
    wand = [simulated(h) for h in q] + [simulated(h+23, 90) for h in q]
    for wrong in ([car[0]]*4, [car[0], car[0], car[2], car[3]]):
        try:
            car_fit(wrong)
            raise AssertionError("bad calibration accepted")
        except ValueError:
            pass
    tag, car_text, wand_text = headers(car, wand)
    assert tag
    out.mkdir(parents=True, exist_ok=True)
    (out / "car.h").write_text(car_text, encoding="ascii")
    (out / "wand.h").write_text(wand_text, encoding="ascii")
    with (out / "vectors.txt").open("w", encoding="ascii") as f:
        for h in range(0, 360, 13):
            for pitch in (0, 17, 55, 89):
                for roll in (-123, -25, 0, 70, 176):
                    print(*simulated(h, pitch, roll), *orientation(h, pitch, roll)[0],
                          *simulated(h, device="car"), radians(h), file=f)


if __name__ == "__main__":
    generate(Path(sys.argv[1]))
