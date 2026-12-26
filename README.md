# gpcc
This filter decodes point clouds compressed with G-PCC, MPEG's geometry-based point cloud coding (ISO/IEC 23090-9), and gives them as PLY files that the mesh3d filter draws.

## How to use it

Name both filters: `with="gpcc_1;mesh3d_1"`. In an image the cloud is drawn from a
fixed point of view; in an interactive canvas it is a scene that is turned by hand,
which takes a full solver and mesh3d 1.5.2 or later.

## What is read

The file is what MPEG's test model, [TMC13](https://github.com/MPEGGroup/mpeg-pcc-tmc13),
writes: the units of the bitstream one after the other, each with its type and its
length (annex B of the standard). There is no usual extension for it; `.gpcc` is the
one taken here, and a file is also recognised by its first bytes.

| | Read | Not read |
|---|---|---|
| Geometry | octree, triangle soup, predictive geometry, angular modes | |
| Attributes | colours (RAHT, prediction, lifting, raw) and reflectance | other attributes: normals, frame index... |
| Sequences | the first cloud | the following ones; a file that starts with a cloud predicted from another one |
| Container | none | G-PCC in ISO base media files (ISO/IEC 23090-18) |

Colours are turned into RGB, from BT.709 or YCgCo. A reflectance, when there are no
colours, becomes a grey: white is the value that one point in a hundred exceeds. The
axes are put back in the order x, y, z, and the unit is that of the source.

## Checks

- 15 encodings that cover the tools above were compared with what the test model
  itself decodes: the same points, in the same order, with the same positions and
  the same colours. When the source is in metres, positions differ by the rounding of
  a float, 2 millionths at most.
- 45 000 damaged files, run natively with the address sanitizer of clang and the
  checks of libc++: none crashes or runs forever. The test model was not written for
  such files, and many of its checks are ours: see `mpeg-pcc-tmc13.patch`.
- 270 000 points decode in 0.3 second natively, 570 000 in 1.2 second.

## Licence and patents

The module joins filter sources under LGPL-2.1-or-later and the test model, under
BSD-3-Clause: see `LICENCE`. That licence grants no patent rights. G-PCC is a recent
standard, and using it may take licences from the holders of its patents.

## Building the library

`lib/libtmc13dec.a` is the decoder of TMC13, release 23.0-rc2, with the changes of
`mpeg-pcc-tmc13.patch`, in the third-party libraries of the player;
`build_thirdparties.sh`, in the same place, builds it.

## Requirements

[CMake](https://cmake.org/) is used as a build system. To install it, follow
[Debian build instructions](developing_in_debian.md).

[Emscripten SDK](https://emscripten.org/) is required for building
WebAssembly artifacts. To install it, follow the
[Download and Install](https://emscripten.org/docs/getting_started/downloads.html)
guide:

```bash
cd $OPT

# Get the emsdk repo.
git clone https://github.com/emscripten-core/emsdk.git

# Enter that directory.
cd emsdk

# Download and install the latest SDK tools.
./emsdk install latest

# Make the "latest" SDK "active" for the current user. (writes ~/.emscripten file)
./emsdk activate latest
```

## Building the accessor

```bash
# Setup EMSDK and other environment variables. In practice EMSDK is set to be
# $OPT/emsdk.
source $OPT/emsdk/emsdk_env.sh

# Assuming you are in the root level of the cloned repo :
emcmake cmake .
emmake make
```

Once built, you can use and distribute gpcc_1.wasm with your universal tags.

## Documentation

For more details, please visit our documentation at https://bevara.com/documentation/develop/.
