# RayTracing
My personal project to implement a **Monte Carlo path tracer** in 1 month following Peter Shirley's ray tracing trilogy *Ray Tracing in One Weekend*, *Ray Tracing: The Next Week* and *Ray Tracing: The Rest of Your Life*.  

This project has covered all the base techniques presented in the books. In addition, I added a few advanced rendering features and corrections to the original code, which makes it a (slightly) advanced ray tracing renderer :)

## Loading scenes

Build with Visual Studio and C++17. To render, pass the scene file and the output PNG path in that order. The renderer reports an error if either is missing. Use `--check` with the scene file to validate its assets and print the scene tree without rendering.

```powershell
.\x64\Release\RayTracer.exe --check assets/scenes/book3.scene
.\x64\Release\RayTracer.exe assets/scenes/book3.scene output/book3.png
```

For a quick preview, override any combination of `--resolution`, `--samples` and `--max-depth`. Omitted settings come from the scene. The console tree shows the effective values, including with `--check`.

```powershell
.\x64\Release\RayTracer.exe assets/scenes/book1.scene previews/book1.png --resolution 480x320 --samples 4 --max-depth 8
.\scripts\render-demo.cmd "previews/crystal bunny.png" --resolution 320x320 --samples 4 --max-depth 8
.\scripts\render-glossy.cmd --samples 8
```

Each [Windows launcher](scripts) runs the x64 Release build. Put a custom output path first or omit it to use `output/<scene-name>.png`. The renderer creates missing parent directories and replaces an existing image at the selected path. It refuses to overwrite any file loaded as part of the scene.

| Scene | Resolution | Contents | Launcher |
| --- | --- | --- | --- |
| [book1.scene](assets/scenes/book1.scene) | 1200 × 800 | *In One Weekend* with moving spheres and depth of field | [render-book1.cmd](scripts/render-book1.cmd) |
| [book2.scene](assets/scenes/book2.scene) | 800 × 800 | *The Next Week* with fog, Earth, marble and the sphere cluster | [render-book2.cmd](scripts/render-book2.cmd) |
| [book3.scene](assets/scenes/book3.scene) | 600 × 600 | *The Rest of Your Life* with a rotated box and a glass sphere | [render-book3.cmd](scripts/render-book3.cmd) |
| [sah_bvh.scene](assets/scenes/sah_bvh.scene) | 1200 × 1200 | White bunny. Define `DEBUG_BVH` in [bvh.h](source/3d/bvh.h) and rebuild to see the BVH colors. | [render-sah_bvh.cmd](scripts/render-sah_bvh.cmd) |
| [glossy.scene](assets/scenes/glossy.scene) | 1200 × 1200 | Bunny with a glossy gold material override | [render-glossy.cmd](scripts/render-glossy.cmd) |
| [demo.scene](assets/scenes/demo.scene) | 1200 × 1200 | Cloud and crystal bunny in the Cornell box | [render-demo.cmd](scripts/render-demo.cmd) |

Book 1 and Book 2 keep their layouts between runs. Edit the [sphere field](assets/prefabs/objects/sphere_field.prefab), [ground blocks](assets/prefabs/objects/ground_blocks.prefab) or [sphere cluster](assets/prefabs/objects/sphere_cluster.prefab) to change individual objects. The moving spheres still travel during the camera's shutter interval.

Each `.scene` supplies the full render and camera settings. See the [scene and prefab guide](source/scene/README.md) for how to reuse the [Cornell box](assets/prefabs/rooms/cornell_box.prefab), [cloud](assets/prefabs/volumes/cloud.prefab) and [bunny](assets/prefabs/objects/bunny.prefab).

## Demo Scene
Cornell box with volumetric clouds and a colored crystal bunny, 1024 ray samples per pixel
![DEMO](https://github.com/AmaranthYan/RayTracing/blob/main/output/final/demo_scene_1024.png)

## Advanced Features
Some avanced rendering features are missing from the trilogy or being presented in an introductory way. In this project, I tried to implement a handful of them while reimplementing the others with more optimized/performant algorithms.

### Acceleration Structure
*  BVH using strict Surface Area Heuristic(SAH)  
The original SAH implementation yeilds suboptimal BVH structure when there are sticklike objects along the dominant axis, the strict SAH calculates surface areas along all 3 axes to determine the best possible BVH division. Debug marco has also been added to allow visualization of the BVH structure.  

BVH of scene from the books, spheres|BVH of custom mesh, triangles
:-:|:-:
![BVH1](https://github.com/AmaranthYan/RayTracing/blob/main/output/final/bvh_1.png)|![BVH2](https://github.com/AmaranthYan/RayTracing/blob/main/output/final/bvh_2.png)

### Materials
*  Fresnel-Schlick reflectance for metal
*  Beer-Lambert absorption for dielectric  
Add ray absorption inside dielectric materials based on the Beer-Lambert law, absorption rate can be tuned for each channel of the RGB to create colored dielectrics.
*  Glossy material using Cook-Torrance BRDF model  
Physically based glossy material, each part of the Cook-Torrance BRDF is chosen as follows:  
F - Fresnel-Schlick  
D - GGX Trowbridge-Reitz NDF  
G - Smith GGX Disney  
GGX sampling is used as importance sampling for this material.

Glossy gold bunny, 1024 samples
:-:
![BVH2](https://github.com/AmaranthYan/RayTracing/blob/main/output/final/glossy_1024.png)

### Cloud Volume
*  Worley noise  
Worley noise was implemented in addition to Perlin noise.
*  Non-uniform arbitrary cloud volume using 3D noises  
Cloud volume can be created with a mixture of Perlin and Worley noises and the ray sampling in non-uniform medium is done thanks to Woodcock tracking. I also extended the medium boundary code to accept non-convex shapes as boundaries.

### Renderer
*  optimized random functions  
The original random 3D vector generation in the books adopted a loop and retry strategy, a loop-free method has been put in place to replace it.
*  **Parallel rendering**

   The [parallel tracer](source/parallel/parallel_tracer.h) uses one worker per logical processor reported by the C++ runtime. It falls back to one worker if detection returns zero and caps the count at the available sample jobs. The console reports the worker count for each render. A bounded buffer holds partial sums for up to 32,768 pixels at a time.

   The [path tracer](source/render/path_tracer.cpp) builds the camera and evaluates rays using the loaded scene's geometry, sampling targets and background. Workers accumulate linear colors. After averaging the samples for each pixel, the [image code](source/render/image.cpp) applies gamma correction and packs the RGB channels for PNG output.

*  simple model loading and triangle mesh support  
The OBJ loader accepts triangular faces with positive or relative indices and optional normals and texture coordinates. Triangulate polygons before loading. The loader reports unsupported faces and invalid indices with their line numbers.

## Regression checks
Run `.\tests\run.ps1` from the repository root in a Visual Studio Developer PowerShell with the C++ tools installed. The script builds and runs the checks in a temporary directory. The mesh tests deliberately supply malformed files, so expect a few parser diagnostics before the success message.

## Render benchmark

Build x64 Release, then run `.\tests\benchmark.ps1`. It reports median render and merge time for Book 1, Book 3, Glossy and Demo. Each scene gets one warm-up and seven measured runs at 32 samples per pixel and depth 16. Book 1 uses 192 × 128 pixels and the other scenes use 160 × 160. Timings exclude loading and PNG encoding.

To compare saved executables, pass their paths together. The script rotates the starting build each round and checks that the worker count stays constant. Use `-Raw` to export individual measurements. Random samples vary across renders.

```powershell
.\tests\benchmark.ps1 -Renderer .\before.exe, .\after.exe -Runs 9 -Samples 64
.\tests\benchmark.ps1 -Raw | Export-Csv timings.csv -NoTypeInformation
```
