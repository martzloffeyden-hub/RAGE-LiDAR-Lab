"""Reproduce the delay estimator, passive drift rejection and held-out fit."""
import json
import math
import sys
from pathlib import Path

from check_fixture_trace import save, stamps
from fixture_trace import add, cross, scale, sub, write_rows
from impulse_trace import qualify
from calibrate_wrench import calibrate, transform

CENTER = (.05, -.04, .02)
INERTIA = ((.12, .011, -.008), (.011, .14, .015), (-.008, .015, .11))
ZERO = (0., 0., 0.)


def build(folder, force, offset, contaminate=False, fault=False):
    folder.mkdir()
    save(folder, "run.csv", [("begin", 10000, 98, 0, 0), ("complete", 10000, 98, 480, 0)])
    event = "native_call" if force != ZERO else "sham"
    save(folder, "events.csv", [(event, 5, *stamps(5, 550, 5, 552), 18, 1, *force, *offset)])
    data = []
    for frame in range(5, 10):
        j = ZERO if frame < 7 else force
        dv = add(scale(j, .05), (0., 0., -.012*(frame-5)))
        dw = add(transform(INERTIA, cross(sub(offset, CENTER), j)), (.0008*(frame-5), 0., 0.))
        if contaminate and frame >= 7:
            dw = add(dw, (0., .012, 0.))
        for stage, delta in (("pre", 1), ("post", 90)):
            h = frame*100+delta
            data.append((frame, stage, *stamps(frame, h, frame, h+1), 18, 1, 1, 1, 1, 40,
                         int(fault and frame == 6), 0, 0, 0, 0, 0, 0, 1, *dv, *dw, 0, 0, 0,
                         1, 0, 1, 0, 0, 0, 0, 1, 0, 4, 1, 0, 1, 0))
    save(folder, "samples.csv", data)


def main(output):
    output.mkdir()
    manifest = []
    for axis, force, offset in (("x", (.3,0,0), (0,0,.2)), ("y", (0,.4,0), (.3,0,0)),
                                ("z", (0,0,.45), (0,.4,0))):
        for label, f, r in (("plus", force, offset), ("minus", force, scale(offset, -1)), ("sham", ZERO, ZERO)):
            folder = f"{axis}-{label}"
            build(output / folder, f, r)
            manifest.append(dict(group=axis, role=label, directory=folder))
    for label, force, offset in (("held", (.21,-.12,.08), (.16,.09,-.13)), ("sham", ZERO, ZERO)):
        build(output / label, force, offset)
        manifest.append(dict(group="unseen", role=label, directory=label))
    path = output / "trials.csv"
    write_rows(path, manifest, manifest[0])
    profile = []
    for lag in (0, 1, 2, 3):
        data, _ = qualify(path, lag, .01)
        try:
            result = calibrate(data)
        except ValueError as exc:
            assert lag <= 1, exc
            profile.append({"lag": lag, "rejected": str(exc)})
        else:
            assert lag >= 2
            assert math.dist(result["offset_reference_to_com_m"], CENTER) < 1e-12
            assert abs(result["linear_response_per_native_unit"] - .05) < 1e-12
            assert result["angular_map_symmetric_part_positive_definite"]
            assert max(result["held_out"].values()) < 1e-12 and "native_units_per_newton_second" not in result
            profile.append({"lag": lag, "fit": result})
    for label, fault in (("held_disturbed", False), ("held_collision", True)):
        build(output / label, (.21,-.12,.08), (.16,.09,-.13), contaminate=not fault, fault=fault)
        changed = [dict(row, directory=label) if row["role"] == "held" else row for row in manifest]
        alternate = output / (label + ".csv")
        write_rows(alternate, changed, changed[0])
        try:
            data, _ = qualify(alternate, 2, .01)
        except ValueError as exc:
            assert fault and "collision" in str(exc)
            profile.append({"control": label, "rejected": str(exc).split(": ", 1)[-1]})
        else:
            assert not fault
            residual = calibrate(data)["held_out"]["max_delta_omega_error"]
            assert abs(residual - .012) < 1e-12
            profile.append({"control": label, "angular_holdout_residual": residual})
    (output / "qualification.json").write_text(json.dumps(profile, indent=2)+"\n", encoding="utf-8")
    print("0–1 ticks rejected, 2–3 ticks recover gain and centre; held-out disturbance and collision exposed.")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
