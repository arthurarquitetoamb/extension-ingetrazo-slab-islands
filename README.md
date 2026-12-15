# Slab Islands for IngeTrazo

Slab Islands detects closed contours ("islands") in reference lines and
builds parametric slabs from them in IngeTrazo. Draw the outline, build
the slab, change the lines, and update: the slab follows.

Tested on IngeTrazo 0.6.5.1.

<img width="1600" height="1206" alt="Slab" src="https://github.com/user-attachments/assets/db9a19fe-9efd-41fa-af8c-0a3eb99b6582" />


## Features

- **Island detection** - closed contours in loose lines, including
  island-in-island and adjacent rooms sharing an edge. A selected group
  contributes only the outer boundary of its projection, so a group of
  circular walls gives one clean circular slab.
- **Offset** - grow or shrink the slab contour from the island.
- **Thickness and Elevation** - slab thickness and base elevation, with
  negative elevations allowed.
- **Hole offset** - a second, inward offset that opens a hole through
  the slab, with inner walls.
- **Hole face** - select a face and cut it as a hole through the slab
  already built, at that slab's elevation, angle and thickness,
  whatever plane the reference face was drawn on.
- **Extension face** - select a face and grow the slab by it. The
  extension is produced at the object slab's height, inclination and
  thickness - never at the reference's - and is boolean-welded into
  the old slab, which is never removed. Hole and extension captured
  together both apply.
- **Incline** - slope by degrees or by fall ratio, about the X or Y
  axis or about an axis line you select, with a panel indicator
  showing the side the slab falls to.
- **Parametric update** - Build slabs and Update slabs; reference
  lines are never destroyed.
- Everything is bound to the Z projection: the silhouette is the
  contour seen from above.

## Installation

Copy `slab_islands.py` into one of the IngeTrazo plugin folders:

- `C:\Program Files\IngeTrazo\_internal\plugins`
- `C:\Users\<user>\AppData\Roaming\ingetrazo\plugins`

Restart IngeTrazo. The Slab Islands panel is pinned in the plugins
window.

## License

GPL-3.0-or-later.
