# Chasm City Cable Car

## Overview
A 2D take on the cable cars of Alastair Reynolds' *Chasm City*. A futuristic city grows into a canopy of dead, tree-like buildings; vines hang from the buildings, some free, some draped between two points, some knotted into other vines. A pod with four telescopic arms climbs through them: the arms reach for the vines with their hooks, carry the pod, and let go again to move along the canopy. A controller keeps the pod stable while it moves to the position given by the mouse or the arrow keys.

## Installation
Dependencies: a C++17 compiler and [SDL3](https://github.com/libsdl-org/SDL) (for the web build [emsdk](https://emscripten.org), which ships an SDL3 port).

Build:
```
chmod +x build.sh
./build.sh
```
On Windows via WSL (Ubuntu 24.04 has no SDL3 package, see the script header to build it locally):
```
./build_windows.sh           # native + wasm
./build_windows.sh native    # native binary only
./build_windows.sh wasm      # cable_car.js/.wasm for the website
```
Run with:
```
./bin/cable_car
```

## Controls
Mouse / touch - desired pod position
Arrow keys - move the desired position
C - toggle controller (pod hangs passively from its grips)
F - toggle path finding (default off: straight towards the target)
W - toggle wind
T - toggle the trail drawn by the pod (default off)
D - debug view (reach, preferred grips, arm forces, reference, supported area)
R - respawn the pod
G - grow new vines
P - screenshot (native)
Space - pause
Q / Esc - quit

## Skyline growth demo
A standalone demo (`bin/growth_demo`, `growth_demo.html`) for the background: futuristic skyscrapers whose tops morph into tree-like crowns, drawn in the same translucent style as the canopy. The same skyline is the background of the game (drawn at 0.15 of its size), with the cables hanging from it.

Controls: Space - pause, R - restart, G - new skyline, Up/Down - growth speed, D - show nodes (brightness = growth mask), P - screenshot, Q / Esc - quit

Every building is a closed outline of nodes (counter clockwise). Below the growth start (a bit under half the screen height) the city stays unchanged, above it the outline grows into wide, broccoli-like dead trees:
- branches grow out of the building as new wood: a cap of outline nodes moves with each tip as a block (pointed, narrowing over the growth), the stretched flanks behind it fill with new nodes; the original building is not dragged along, it only follows a smooth warp (sway and flare of the upper tower, the windows follow)
- modelled on the Chasm City sketch: trunks flare towards the top (vase shape), straight limbs (about a fifth of the tower wide) fan up and outwards and turn sideways in a band below a fixed canopy height, so the trees meet in a flat canopy
- main branches start on the roof and on the facades and are long enough to reach the canopy and spread along it; side branches (thinner) get more frequent towards the canopy (at most two levels deep, at most 14 growing tips per tower)
- springs keep the edges of the new wood near their rest length, repulsion (spatial hash) keeps the outlines apart, a little random jitter makes them rugged
- detail gets finer towards the branch ends, so they taper into points
- windows are laid out in the original towers; each corner remembers the wall points to its left and right on its floor, so the windows bend and skew with the walls; windows torn apart by a branch or stretched too far disappear
- growth bursts right after the start and eases off; grown wood hardens after 1.5 s and stops moving, the simulation stops once all tips are done

Nodes are never removed, only inserted, so a node index is a stable attachment point that moves with the growth.

## Parallax skyline
A second, static city (`ParallaxCity`) without growth, in three layers: far towers showing at the top of the screen (faintest), the middle layer filling most of it (the cables hang from its facades and sky bridges, the pod climbs in it) and near rooftops along the bottom (strongest, drawn in front of the pod). The cables all have the same intensity, stronger than the middle layer, and no mounts. The view follows the pod sideways: the far layer shifts with the pod, the middle layer a bit against it and the near one strongly against it. The cables and the pod are drawn shifted with the middle layer, their physics is unaffected (the mouse maps back into it).

The cities are interchangeable: both implement `City` (`include/city.h`), pick one with `cityType` in `include/sim_loop.h` (`CityType::PARALLAX` or `CityType::GROWING`).

## Screen size
The canvas fills its page (or iframe), the window is resizable natively. The view shows at least 30 x 40 m, scaled to fit, the rest of the window shows more of the world (wide screens: wider, phones: taller). Towers, cables and anchors scale with the visible area. After a resize the world is rebuilt for the new view once the size has settled (0.3 s).

## Details

### Vines
The vines are chains of particles simulated with position based dynamics (30 substeps per frame, distance constraints between neighbours, a soft bending constraint over two segments). They hang from 40 random nodes of the middle and near buildings (some of them growing branch tips), which are particles with infinite mass. While the city grows, the anchors follow their nodes (interpolated over the substeps), and cables whose ends move apart pay out rope instead of tearing. In 2D the bending keeps a rope from unwinding a loop, so the cables settle without bending at the start, and a cable found crossing itself bends freely for a second.

### Billboards
The billboards are links to the other pages. Each is a rigid rectangle (four particles, 60 kg, held together by its edges and diagonals) hanging from two cables at its top corners, simulated with the vines. One cable is a bit longer than the other (random side and amount), so the billboards hang tilted. The pod can hold on to the cables and to all four edges of the rectangles. Every billboard picks the pair of anchors that puts it closest to its place on the screen without overlapping another one.

The texts are ordinary html links with the class `billboard` in `cable_car.html`, laid over the canvas. Every frame the simulation passes the position, angle and size of the rectangles to `Module.placeBillboard`, which moves the links. The pod is in front of the billboards: its shapes are recorded while they are drawn, and the page draws them again above the texts (`Module.placeOverlay`, an svg clipped to the rectangles which lets clicks through). To add a billboard, add a link there; the number and the widths of the rectangles follow from the page. The native build shows empty signs.

### Pod and arms
The pod is a rigid body (position, orientation) with 40 kg. Each arm consists of two links which telescope together; inverse kinematics (law of cosines, like the double pendulum robot arm) places the elbow away from the pod, the telescope keeps the elbow at a comfortable bend. Every arm can apply a limited force between its shoulder and the hook; the reaction force acts on the vine, so the pod's weight pulls the vines down. When an arm is stretched to its limit a stiff mechanical stop engages.

### Controller
A reference point moves towards the target with limited speed and acceleration. A PD law on the reference plus gravity compensation gives the desired force, a PD law on the orientation the desired torque. This wrench is distributed onto the grasping arms by a weighted least norm solution (forces along an arm are cheaper than across it) and limited to the motor strength. When the arms are too weak for everything, leveling keeps priority over carrying the weight, which keeps priority over moving; the torque of the mechanical stops is compensated.

### Path finding
The world is covered by a 1 m grid. For every cell the planner counts the distinct vines a pod there could reach (from the current, moving cable positions). Cells with at least three vines are supported. Dijkstra from the pod finds everything reachable over supported cells, with steps through weakly supported cells costing more, so wide, dense corridors are preferred. The goal is the reachable cell closest to the target (the target itself if possible); the path is shortened by string pulling and, if the target lies outside the supported area, the last bit is taken directly. The controller follows a point 3 m ahead on the path; the path is renewed every 0.5 s or when the target moves.

### Gait
Every arm has a preferred grip: out in its natural direction and shifted towards the target. Grip candidates on all vines within reach are scored by their distance to it, with penalties for crowding other hooks, reaching across the pod and floppy vine tips. Vines hidden behind a billboard are no candidates (the pod would seem to hold on to nothing), it takes the edges of the billboard instead.
- free arms reach for the best candidate
- grasping arms stay where they hold on; sliding along the vine towards a better spot can be switched on with `slidingOn` in `include/cable_car.h`
- if at least three arms hold on, the one whose grip can be improved the most lets go and reaches for the better grip
