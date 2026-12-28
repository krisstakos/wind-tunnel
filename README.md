# Wind Tunnel

A small desktop wind tunnel for 3D models. Drop a model in, set the wind, and watch the air flow around it in real time on your graphics card.
Put fans on it to see how air moves through a duct or a case.

![Arrows flowing around the example car](pictures/arrows.png)

The air is simulated by [FluidX3D](https://github.com/ProjectPhysX/FluidX3D) by Dr. Moritz Lehmann. This app adds the window, the model handling
and the fans around an altered version of it. **Not for commercial or military use**, see [License](#license).

| | |
|---|---|
| ![](pictures/speed-slice.png) Slice through the air, pressure on the model | ![](pictures/streamlines.png) Streamlines |
| ![](pictures/vortices.png) Vortices | ![](pictures/pressure-slice.png) Pressure in the air |
| ![](pictures/fan-duct.png) Three fans blowing through a duct | ![](pictures/inspect-part.png) Zoomed in on one part |

- Opens STL, OBJ, GLB and glTF (not Draco-compressed). Models with holes are patched automatically.
- Wind speed, density and viscosity can be changed while it runs, and the model can be moved and turned.
- Fans with real sizes and data sheet values, which snap to openings and screw holes of the model.
- Drag, lift and airflow through each fan, as rough estimates for comparing designs.

## Install

Runs on Linux and needs a graphics card with an OpenCL driver. Made and tested on an Nvidia GTX 1050 Ti with 4 GB.

    sudo apt install g++ make patch pkg-config libglfw3-dev libgl-dev zenity    # Debian, Ubuntu
    git clone --recursive https://github.com/krisstakos/wind-tunnel.git
    cd wind-tunnel
    ./run.sh                 # builds the first time, then starts with an example car
    ./run.sh my-model.stl    # start with your own model

Use `git clone`, not **Download ZIP**: the ZIP doesn't contain the solver. `zenity` is only for the **Open 3D model** button; dropping files works without it.

## Controls

| Action | Result |
|---|---|
| Drop a file on the window | Load a model |
| Double-click the model | Shrink the tunnel around that spot, for finer detail |
| Click the model or a fan | Open its settings |
| Drag the model or a fan | Move it |
| Drag a corner of a fan | Resize it |
| Drag the cube | Turn the view freely |
| Click a side, edge or corner of the cube | Look from there; a side again for the opposite one |
| Ctrl+S | Save the setup |
| Right-drag | Rotate the model |
| Drag the background | Look around |
| Wheel / middle-drag | Zoom / shift the view |
| Space | Pause |
| Ctrl+click a slider | Type a number |

Set **Real length** after loading a model: files rarely say how big the object really is, and forces depend on it.

**Save picture** saves the view to `pictures/`.

![Looking from an edge of the cube](pictures/view-cube.png)

## Testing fans and ducts

![Free openings are marked, a click puts a fan there](pictures/fan-openings.png)

1. Export the duct **without** the fans in it, only with the openings for them. Open it and check **Real length** under **Model**.
2. Under **Fans** press **Add fan**. It goes to the best free opening: centered, aligned with the screw holes, flat on the surface.
   The wind switches off and the model turns into glass. Other free openings show a **+**, click it to put a fan there.
3. **Copy beside** adds the next fan right next to it. Drag fans to move them (they snap to openings), pull a corner to
   resize, Shift+drag for forward and back. **Place by click** puts a fan flat on any spot of the model.
4. Type in airflow and static pressure from the data sheet (Ctrl+click a slider to type).
5. Wait until "settling..." is gone, then read how much air each fan really moves.

A fan follows a straight line between its two data sheet values. Real curves bend, and noise, blade shape and bearings are not
simulated. A fan in the open reads about 17 % below its data sheet, so compare designs with each other instead of trusting
single numbers. The duct should be at least 8 cells wide at its narrowest place (see "Smallest visible detail" under **Tunnel**).

## Saving

**Save setup** keeps the model, fans, settings and view in `setups/NAME.tunnel`, a small text file. The 3D model itself is not
copied, only its path: export a changed model over the old file and open the setup again to test the new version with the same fans.
The current state is also saved all the time as "Last session".

## Coordinates

X is the direction of the wind, Y is sideways, Z is up, all in mm. Fans are counted from the middle of the model, everything else
from the middle of the tunnel. The axes in the picture show the one that belongs to the open tab.

## Inspecting one part

The grid always has the same number of cells, so a smaller tunnel means finer detail. Double-click a part, or shrink the tunnel
under **Tunnel**, then drag the model until the part you want is inside. **Fit whole model** goes back.

What is outside of the tunnel doesn't exist for the air. To see a rear wing in the wake of the car, keep the car in front of it
inside too. Forces are only for the part that is inside.

## How far to trust it

It is good for seeing where air goes and for comparing two shapes at the same settings. The numbers are rough and read high:

| Test | Here | Reference |
|---|---|---|
| Sphere, Reynolds number 100 | 1.24 | 1.09 |
| Sphere, Reynolds number 1000 | 0.64 | 0.47 |
| Example car at 72 km/h, Fast quality | 1.1 | 0.3 to 0.5 for typical real cars |

The picture shows your original model, but the simulation builds it from small cubes ("Show grid cells" shows them), so smooth surfaces
become stairs for the air, most of all when the model is rotated. Higher quality makes the cubes smaller. Turbulence finer than a cube is approximated.
The Reynolds number on screen is that of the real object; at high values the grid behaves like a lower one.

## Development

`make` builds, `./wind-tunnel --test` runs all tests, `./wind-tunnel --test NAME` runs one
(voxels, files, setup, mounts, picture, empty, sphere100, sphere1000, moving, car, inspect, fan, tilted, duct, closed, wing, stress).

| File | Purpose |
|---|---|
| `src/main.cpp` | Window, controls, overlay |
| `src/sim.cpp` | Units, model placement, forces, camera |
| `src/voxelizer.cpp` | Triangles to grid cells |
| `src/mesh.cpp` | File loading, example shapes |
| `src/mounts.cpp` | Finds openings and screw holes for fans |
| `src/setup.cpp` | Saves and opens setups |
| `src/tests.cpp` | Tests |
| `third_party/fluidx3d` | The original FluidX3D, as a submodule |
| `patches/fluidx3d.patch` | Our changes to it, marked with "wind-tunnel" |

The build copies the solver to `build/fluidx3d` and applies the patch there, so the submodule stays original. To change the solver, change the patch.

## License

Our own code has the same conditions as FluidX3D, see [LICENSE.md](LICENSE.md): free for personal, educational and public research use,
not for commercial or military use.

The solver is [FluidX3D](https://github.com/ProjectPhysX/FluidX3D), Copyright (c) 2022-2026 Dr. Moritz Lehmann. This app uses an **altered version** of it
and is not the original FluidX3D. [Its license](https://github.com/ProjectPhysX/FluidX3D/blob/master/LICENSE.md) applies to the solver, to the patch and so to
the app as a whole: personal, educational and public research use is allowed, commercial and military use and training AI models on the source are not.
If you publish binaries or results made with an altered version, you must publish its source too. For scientific publications, cite
[the articles listed there](https://github.com/ProjectPhysX/FluidX3D#references).

[Dear ImGui](https://github.com/ocornut/imgui) and [cgltf](https://github.com/jkuhlmann/cgltf) are MIT licensed, their licenses are in `third_party`.
