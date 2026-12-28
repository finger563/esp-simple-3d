# ESP Simple 3D

Textured 3D models, turning at 30 pictures a second on an ESP32-S3-BOX or
ESP32-S3-BOX-3. The chip has no GPU, and the app has no frame buffer: two CPU
cores draw every pixel while the display is being filled.

<p align="center">
  <img src="docs/tour.webp" width="404" alt="An ESP32-S3-BOX that shows a room with crates, a snowy heliport, a bedroom from a game, a soldier, a game console, a mask, a yellow creature and a colorful letter N, each turning" />
</p>

Press the boot button for the next model, or put your own `.glb` into
[`fs/models`](./fs/models).

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [ESP Simple 3D](#esp-simple-3d)
  - [The models](#the-models)
  - [Try it](#try-it)
    - [Without building it](#without-building-it)
    - [Build and flash](#build-and-flash)
  - [Show your own model](#show-your-own-model)
  - [How a picture is made](#how-a-picture-is-made)
  - [How fast it is](#how-fast-it-is)
  - [On the real thing](#on-the-real-thing)
  - [Where it comes from](#where-it-comes-from)
  - [Developing](#developing)
    - [Code style](#code-style)

<!-- markdown-toc end -->

## The models

It begins in a room with two crates. After that come thirteen models, from a mask
of 70 triangles to a whole level of 1,265 with 64 textures. Together they take
less than 2 MB of flash:

<p align="center">
  <img src="docs/models.webp" width="824" alt="The room and the thirteen models of this repository, all turning once round" />
</p>

<sub>The clips on this page are made on a computer by the app's own code, at the
speed of the BOX. The outline of the BOX is drawn round them, and the 4 seconds
that it takes to load the level are cut short.</sub>

## Try it

### Without building it

Each [release](https://github.com/finger563/esp-simple-3d/releases) has a program
for Windows, macOS and Linux that flashes the BOX, with the models. Plug it in and
run the one for your computer.

### Build and flash

You need ESP-IDF v6.1 or newer, and the submodule:

```
git submodule update --init
```

Build the project, flash it together with its models, and watch what it says:

```
idf.py -p PORT flash littlefs-flash monitor
```

After that `idf.py -p PORT flash` is enough, until you change something in
`./fs`.

(Replace PORT with the name of the serial port to use. To exit the serial
monitor, type ``Ctrl-]``. The Getting Started Guide of ESP-IDF has the full steps
to configure and use it.)

The log tells how large each model is and how fast it is drawn:

```
[Simple3d/I][73.220]: snake.glb: 628 triangles and 10 textures in 366 KB, read in 653 ms
[Simple3d/I][78.329]: snake.glb: 30.5 pictures a second, 632 triangles
```

## Show your own model

1. Put a `.glb`, `.gltf` or `.obj` file into [`fs/models`](./fs/models).
2. Run `idf.py -p PORT littlefs-flash`.
3. Press the boot button until it is there.

To see beforehand what a model will look like, drop it into the
[Scene Lab](https://esp-cpp.github.io/espp/apps/scene_lab.html). It runs the same
renderer and the same loader in the browser.

- PNG and JPEG textures work. Animations and skins do not.
- There is room for 1,800 triangles in a picture, 3,000 vertices and 80 separate
  pieces. If a model needs more, some of it is not drawn and the log says so. The
  limits are in [`main/painter.cpp`](./main/painter.cpp).
- A model may take 4 MB of memory, and all files together 4 MB of flash.

## How a picture is made

A picture of 320 x 240 pixels and its depths take 300 KB, which is nearly all of
the chip's internal memory. The external memory would hold it, but is a lot
slower. So the picture is made in ten strips of 24 lines:

1. The models are moved in front of the camera. What faces away or is out of view
   is dropped.
2. Each core takes the next strip that nobody has begun, and draws the triangles
   in it: texture, light and depth for each pixel, all in internal memory.
3. The strip goes to the display by DMA. Meanwhile the core draws the next one
   into its second buffer.

[espp](https://github.com/esp-cpp/espp) does the hard parts, and you can use them
in your own project:

| Component | What it does here |
|---|---|
| [render3d](https://esp-cpp.github.io/espp/display/render3d.html) | Draws the strips |
| [gltf](https://esp-cpp.github.io/espp/display/gltf.html) | Loads the models |
| [png](https://esp-cpp.github.io/espp/display/png.html) | Decodes the textures in them |

What is left is short: [`main/scene.cpp`](./main/scene.cpp) says what there is to
see, and [`main/painter.cpp`](./main/painter.cpp) brings the strips to the
display.

## How fast it is

Pictures a second, measured on an ESP32-S3-BOX:

| Model | Triangles | Now | First engine |
|---|---:|---:|---:|
| The room with crates | 43 | 30 | 9 |
| `gamecube.glb` | 108 | 31 | 15 |
| `pikachu_pokemon_snap.glb` | 352 | 31 | 8 |
| `snake.glb` | 628 | 31 | 5 |
| `fire_red_bedroom.glb` | 972 | 28 | 5 |
| `mgs1_heliport.glb` | 1,265 | 28 | 5 |

More than about 32 is not possible, because the display's bus needs 31 ms for a
whole picture. The first engine is the one that this project
[began with](#where-it-comes-from), also built with `-O2`.

## On the real thing

These were filmed with the first engine:

https://github.com/user-attachments/assets/e9ab1b37-0bc5-4236-88be-c9c24fec27ad

<p align="center">
  <img width="32%" alt="A model on the BOX" src="https://github.com/user-attachments/assets/20464188-e295-4f61-bd72-6d075cb99742" />
  <img width="32%" alt="A model on the BOX" src="https://github.com/user-attachments/assets/f007ae79-d2d8-42a0-ad8b-6a3e429d2344" />
  <img width="32%" alt="A model on the BOX" src="https://github.com/user-attachments/assets/15cbc7c7-8955-411f-92e9-07f1944347f2" />
  <img width="32%" alt="A model on the BOX" src="https://github.com/user-attachments/assets/bd507bdb-18aa-45e5-9b6b-a0636da2287e" />
  <img width="32%" alt="A model on the BOX" src="https://github.com/user-attachments/assets/d10ee059-dcfa-4da8-8ac0-1b5e6d3ff2c1" />
  <img width="32%" alt="A model on the BOX" src="https://github.com/user-attachments/assets/772ac5d3-6a08-4c7c-b84d-7239ee866ef1" />
</p>

## Where it comes from

This project began with a port of the textured 3d rasterization engine from
[finger563/cs283-project](https://github.com/finger563/cs283project) that I
wrote a long time ago while in undergrad / early grad school. That engine is in
this repository's history, up to commit `9bc7c2f`. The room with its crates is
still the same.

## Developing

If you're developing code for this repository, it's recommended to configure
your development environment:

### Code style

1. Ensure `clang-format` is installed
2. Ensure [pre-commit](https://pre-commit.com) is installed
3. Set up `pre-commit` for this repository:

  ``` console
  pre-commit install
  ```

This helps ensure that consistent code formatting is applied, by running
`clang-format` each time you change the code (via a git pre-commit hook) using
the [./.clang-format](./.clang-format) code style configuration file.

If you ever want to re-run the code formatting on all files in the repository,
you can do so:

``` console
pre-commit run --all-files
```
