# Windows x64 build

## Package the model

Run from the repository root with Python 3.14.

    python -m pip install numpy opencv-python
    python -B build_final.py

The script starts from the pre-bake BEM in `inputs/models`, bakes the highlights into the iris texture, validates the model and writes `out/Cheyanne-One true final.zip`. It uses the prebuilt DLL in `inputs/modules`. The original PMX and textures are in `src`.

## Compile the physics module

Install CMake, Visual Studio 2022 with the x64 C++ tools and the Windows SDK.

    cmake -S . -B build -G "Visual Studio 17 2022" -A x64
    cmake --build build --config Release --parallel
    python -B build_final.py --compiled

The last command packages the newly compiled DLL.
