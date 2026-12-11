# Pins

The point attribute `__pin` (`kPinAttribName`, `Box3DPins.cpp`): a piece is held where it is by a constraint line from
the world, as RBD Bullet Solver's pin solver (its `pin` SOP Solver DOP, read from Houdini 22.0 and measured against it:
tests below). Index and rules: [CLAUDE.md](../../CLAUDE.md).

* **Reading.** `refreshMotion` calls `readPinsOf` under its geometry lock: every point with `__pin` above 0 (an int
  attribute, or a float one rounded) into `Box3DObjectSync::pins` (`Box3DPinEntry`, a `Box3DSparsePoints`), again only when
  the attribute's data id or the point count change (`pointAttribSignature`). `refreshPins` sets `pins.any`. A whole
  object has no points and is never pinned.
* **When.** `updatePins` runs after the step, after `writeSticky` (Updating Pins), as Bullet's pin solver runs after
  its step: a piece pinned on a frame moves through that frame and holds from the next, and when released it starts
  from rest a frame later. The joint is made from the line by the next step's `syncJoints`, as for any line.
* **Types.** `pinType`: 1 Glue, 2 Hard, 3 Soft, the SideFX data Bullet's lines name; any other value pins nothing. The
  line's `constraint_name` is that data's default Data Name if the network has it, else the smallest name with that
  SideFX type (`kindNameFor`). Glue holds the piece as it is (`current_P` / `current_orient` at its position with no
  turn, as a sticky line, [joint-live-frames.md](joint-live-frames.md)) and never breaks (`strength` -1). Hard and Soft
  have `constraint_type` all and `restlength` 0, and their anchor on the piece is the rest point under its position
  now (`nowToRest`), so the joint turns the piece back to its rest rotation, as Bullet's do: Hard eases back, Soft
  (`stiffness` and `dampingratio` as Bullet's line) snaps. Their `current_orient`, where the network has it, is 0,
  "not written". Float attributes the write adds default to `kUnsetFloat`, so the network's other lines keep their
  node values. `__primid` is -1, as Bullet's (no primitive of the input).
* **Lines.** Two points, the piece's first (its `name`, `pieceName`) and the world's (`name` ""), Bullet's order, in the
  primitive group `kPinGroup`. A piece needs a unique point `name`, else `Warning::PinNoName`. The network
  (`pickPinNetwork`) is the piece's object's internal one if it has the data, else the external one with the lowest
  key; none, or one `writableNetworkGeometry` refuses, is `Warning::PinNoNetwork`.
* **Release.** A piece with no `__pin`, or one that is not dynamic, has its lines put in `broken` and out of
  `kPinGroup` (Bullet deletes them); the next sync drops the joint. Not while some object's names are unknown
  (`namesKnown`), when its lines could belong to any piece. A line Break Thresholds broke stays in the group, so its
  piece is pinned again only after its `__pin` went to 0. A `__pin` that changes between 1, 2 and 3 keeps its line, as
  in Bullet.
* **Velocity.** While a line holds, `zeroHeldPieces` zeroes the piece's velocity after every step, as Bullet's pin solver
  zeroes `v` / `w`: in Box3D, the mirror and the point, with `noteOwnWrite`, so the next sync sees no edit. A piece in a
  Glue as One Body compound is left to its compound.
* **Skipping.** A plan (`planPins`: read the lines, add and release) runs only when `pinStateKey` changes (the body and
  name versions, each object's `pins.signature()`, and per network the pin group's, `broken`'s and `name`'s data ids, the
  primitive count and the kinds) or a held or idle piece's dynamic state changed; the key is taken again after the
  writes. Otherwise only the velocity pass runs. A network written to has its `fingerprint` zeroed, so the next sync
  reads it whole.
* **Overwrite with SOP.** A network re-imported every step loses the lines, so each step re-adds them after it and the
  piece falls about a frame's worth each frame, as it does in Bullet (`solver_sop_pin_reload_bullet` measures both).
* **Solver SOP.** `__pin` is in the Override Attributes default (`OVERWRITE_DEFAULT`), so animating it reaches the
  simulation with Override Attributes from SOP on; see [solver-sop.md](solver-sop.md) for the constraint network a pin
  turns on.
* Tests: `solver_sop_pin_bullet`, `solver_sop_pin_with_joints`, `solver_sop_pin_reload_bullet`. Box3D Configure's Pin
  is the setup-time kind (lines made in SOPs, [configure.md](configure.md)).
