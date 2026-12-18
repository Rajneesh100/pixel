from build123d import Pos

import assembly
from parts import clamp, core, foot, leg, shell, tray, wheel

assembly.register("core", core.make_core, "C")
assembly.register("floor", core.make_floor, "C")
assembly.register("upper link", leg.make_link, "R", "upper_link")
assembly.register("lower link", lambda R: Pos(0, 0, -R.layout.pivot_gap) * leg.make_link(R), "R", "lower_link")
assembly.register("foot", foot.make_foot, "R", "foot")
assembly.register("encoder arm", foot.make_encoder_arm, "R", "foot")
assembly.register("wheel", wheel.make_wheel, "R", "foot")
assembly.register("tray", tray.make_tray, "C")
assembly.register("lid", tray.make_lid, "C")
assembly.register("clamp base", clamp.make_base, "C")
assembly.register("phone jaw", clamp.make_jaw, "R")
assembly.register("phone pads", clamp.make_pads, "R")
assembly.register("shell", shell.make_shell, "R")
