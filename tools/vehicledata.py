"""
Writes src/vehicledata.hpp, how each land vehicle stands and drives, and what every vehicle weighs:

    python tools/vehicledata.py <gta folder> <open.mp SDK folder> src/vehicledata.hpp

The height over the ground is the one the game settles the springs at, from the suspension in
handling.cfg, the wheel sizes in vehicles.ide and the wheel places of the open.mp SDK. tests/rest.pwn
checks it with vehicles saved on the map.
"""

import re
import sys

TOYS = {441, 464, 465, 501, 564, 594}
LAND = {"car", "mtruck", "quad", "bike", "bmx"}


def handling(path):
    table = {}
    for line in open(path, encoding="latin-1"):
        parts = line.split(";")[0].split()
        if len(parts) < 30 or parts[0][0] in "!$%^":
            continue
        table[parts[0]] = {
            "mass": float(parts[1]), "top": float(parts[12]), "acceleration": float(parts[13]), "brake": float(parts[17]), "lock": float(parts[20]),
            "force": float(parts[21]), "upper": float(parts[24]), "lower": float(parts[25]),
            "flags": int(parts[31], 16) & 0xFFFFFFFF,
        }
    return table


def models(path):
    table = {}
    inside = False
    for line in open(path, encoding="latin-1"):
        line = line.split("#")[0].strip()
        if line in ("cars", "end"):
            inside = line == "cars"
            continue
        parts = re.split(r"[,\s]+", line)
        if inside and len(parts) > 4:
            table[int(parts[0])] = {"name": parts[1].lower(), "type": parts[3], "handling": parts[4], "front": float(parts[12]) if len(parts) > 14 else 0.0, "rear": float(parts[13]) if len(parts) > 14 else 0.0}
    return table


def wheels(path):
    numbers = [float(x) for x in re.findall(r"-?\d+\.\d+(?=f)", open(path, encoding="utf-8").read())]
    width = len(numbers) // 212
    return {400 + i: (numbers[i * width + 14], numbers[i * width + 17]) for i in range(212)}


def main(game, sdk, out):
    specs = handling(game + "/data/handling.cfg")
    places = wheels(sdk + "/include/Server/Components/Vehicles/Impl/vehicle_models.hpp")
    rows, masses = [], []
    cars = models(game + "/data/vehicles.ide")
    for model in range(400, 612):
        car = cars.get(model)
        spec = specs.get(car["handling"]) if car else None
        masses.append("%i" % spec["mass"] if spec else "0")
        if spec is None or car["type"] not in LAND or model in TOYS:
            rows.append("\t{},")
            continue

        def over(place, scale):
            top = place + spec["upper"]
            bottom = place + spec["lower"] - scale / 2
            return -(top + (bottom - top) * (1 - 1 / (8 * spec["force"])))

        height = (over(places[model][0], car["front"]) + over(places[model][1], car["rear"])) / 2
        rows.append("\t{ %.3ff, %.1ff, %.1ff, %.2ff, %.1ff }," % (height, spec["top"] / 3.6, spec["acceleration"], spec["brake"], spec["lock"]))
    with open(out, "w", newline="\n") as file:
        file.write("""#pragma once

#include "physics.hpp"

#include <array>
#include <cstdint>

namespace physics {

/**
 * How each land vehicle stands and drives, from model 400 on, written by tools/vehicledata.py. A model
 * that is not a land vehicle has no height.
 */
constexpr std::array<VehicleTraits, 212> VehicleTraitsTable = { {
%s
} };

/**
 * What each vehicle weighs in the game, in kilograms, from model 400 on.
 */
constexpr std::array<uint16_t, 212> VehicleMassTable = { {
%s
} };

}
""" % ("\n".join(rows), "\n".join("\t" + ", ".join(masses[i:i + 16]) + "," for i in range(0, 212, 16))))


if __name__ == "__main__":
    main(*sys.argv[1:])
