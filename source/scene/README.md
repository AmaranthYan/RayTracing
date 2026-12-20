# Scenes and prefabs, version 1

| File | Role | Required blocks | Can contain instances |
| --- | --- | --- | --- |
| `.scene` | Renderable root passed to the tracer | `Render`, `Camera`, `World` | Yes |
| `.prefab` | Reusable asset loaded by `Instance` | `World` | Yes |

Both file types require `Version 1` and a nonempty `World`. The loader rejects a `.prefab` as the root, a `.scene` as an instance, and any `Render` or `Camera` declaration in a prefab. The root controls the camera and render settings for the entire hierarchy.

Build the project with Visual Studio and C++17. Run these commands from the repository root, adjusting the executable path for your build.

```powershell
.\x64\Release\RayTracer.exe --check assets/scenes/demo.scene
.\x64\Release\RayTracer.exe assets/scenes/demo.scene output/demo.png
.\scripts\render-demo.cmd "previews/crystal bunny.png" --resolution 320x320 --samples 4 --max-depth 8
```

Rendering requires a `.scene` file followed by an output file. Relative command-line paths start at the working directory. The tracer prints the resolved scene tree, creates any missing output directories and writes a PNG to the supplied path. Reusing that path replaces the image. The tracer rejects destinations that refer to the scene, a loaded prefab, a mesh or an image texture, including aliases of those files.

For each bundled scene, [scripts](../../scripts) contains a `render-<name>.cmd` launcher that supplies the scene and `output/<name>.png` to the x64 Release build. Pass a path as the first argument to override that destination.

`--check` requires only the scene path. It loads all assets and prints the tree without tracing rays or writing a file. Missing arguments, invalid assets and write failures return a nonzero exit code. Scene diagnostics include the source file, line and column.

## Preview overrides

The renderer and all launchers accept these optional settings. Each applies to one invocation. The loader validates the required scene fields before applying overrides and uses the scene's values for anything omitted.

| Option | Scene field | Effect |
| --- | --- | --- |
| `--resolution 480x320` or `--resolution 480 320` | `resolution` | Sets the width and height in pixels. The camera uses the new aspect ratio. |
| `--samples 4` | `samples` | Sets the number of samples per pixel. |
| `--max-depth 8` | `max_depth` | Limits the number of ray segments traced per sample. |

Use positive integers and specify each option at most once. To inspect the effective settings without rendering, put `--check` first. The following commands print the same render settings and then render the preview to a separate file.

```powershell
.\scripts\render-book1.cmd --check --resolution 480x320 --samples 4 --max-depth 8
.\scripts\render-book1.cmd previews/book1.png --resolution 480x320 --samples 4 --max-depth 8
```

## A complete scene

Save the following as `assets/scenes/ball.scene` and run `RayTracer.exe assets/scenes/ball.scene output/ball.png`.

```text
Version 1

Render {
    resolution [320 200]
    samples 8
    max_depth 10
    background [0.7 0.8 1]
}

Camera : perspective {
    position [0 1 -5]
    look_at  [0 0 0]
    up [0 1 0]
    vfov 35
    aperture 0
    focus_distance 5
    shutter [0 0]
}

Material "clay" : lambertian { albedo [0.8 0.25 0.1] }

World {
    Shape : sphere {
        center [0 0 0]
        radius 1
        material "clay"
    }
}
```

Both formats support top-level `Parameter`, `Material` and `Texture` declarations. Declarations can appear after their use.

## Syntax

- Use plain text. Keywords, resource names and parameter names are case sensitive. A `#` starts a comment outside a string and continues to the end of the line.
- Braces enclose a block. A colon introduces a type. A field is a name followed by a value. Spaces and line breaks separate tokens. Indentation is optional.
- Write finite decimal numbers, including scientific notation, or `true` and `false`. Write vectors as `[x y]` or `[x y z]`. Colors use linear RGB. Emission can exceed 1.
- Double quotes delimit strings, names and paths. Use `\"` for a quote and `\\` for a backslash. Prefer forward slashes in paths. Relative instance, mesh and image paths start at the file containing the directive. The examples use `assets/scenes/`, `assets/prefabs/`, `assets/models/` and `assets/textures/`.
- A value can also be a parameter reference like `$surface`. Sampling proxies additionally accept the built-in `bounds` properties below. There are no arithmetic expressions or scripts.
- Unknown fields, duplicate declarations in the same namespace, invalid values and missing resources are errors. Multiple shapes, transforms and instances are allowed.

## Camera and rendering

Every `.scene` must specify both blocks and all 11 fields shown below. The loader reports any missing field by name. These values come from the demo.

```text
Render {
    resolution [1200 1200]
    samples 1024
    max_depth 50
    background [0 0 0]
}

Camera : perspective {
    position       [278 278 -800]
    look_at        [278 278 0]
    up             [0 1 0]
    vfov           40
    aperture       0
    focus_distance 10
    shutter        [0 0]
}
```

Resolution is width then height in pixels. Samples per pixel and maximum path depth are positive integers. The camera derives the aspect ratio from the resolution. Vertical field of view is in degrees between 0 and 180. Aperture must be nonnegative and focus distance positive. The view direction and up vector must be nonzero and nonparallel. Shutter times are ordered from open to close. Equal times freeze motion.

## Instances and typed parameters

Each file has its own names. Use `Parameter "name" : type` followed by an optional default to expose a prefab value to its parent. Omitting the default makes the value required. `Set` binds a value on one instance. You can instance the same prefab many times with different bindings. Parameters declared in the root need a value because the root has no parent.

**Prefab**  `assets/prefabs/objects/ball.prefab`

```text
Version 1
Parameter "surface" : material
Parameter "size"    : float 1

World {
    Shape : sphere { center [0 0 0] radius $size material $surface }
}
```

**Root scene**  `assets/scenes/pair.scene`

```text
Version 1
Render { resolution [320 200] samples 8 max_depth 10 background [0.7 0.8 1] }
Camera : perspective {
    position [0 0 -5]
    look_at [0 0 0]
    up [0 1 0]
    vfov 40
    aperture 0
    focus_distance 5
    shutter [0 0]
}

Material "silver" : metal { albedo [0.8 0.85 0.88] fuzz 0.1 }
Material "glass" : dielectric { ior 1.5 }
Parameter "finish" : material "glass"

World {
    Instance "../prefabs/objects/ball.prefab" {
        Translate -1 0 0
        Set "surface" "silver"
    }
    Instance "../prefabs/objects/ball.prefab" {
        Translate 1 0 0
        Set "surface" $finish
        Set "size" 0.75
    }
}
```

A bare `Instance "file.prefab"` works when all parameters have defaults. The parent resolves each `Set` value in its own scope. A forwarded resource retains its identity even when a child has a resource with the same name. A child resolves its defaults locally. Parameter types must match, including `color` versus `vec3`. Use the following types.

| Type | Example |
| --- | --- |
| `float`, `int`, `bool` | `0.08`, `16`, `true` |
| `vec2`, `vec3`, `color` | `[0 1]`, `[0 2 0]`, `[1 0.8 0.2]` |
| `string` | `"bunny.obj"` |
| `material`, `texture` | `"glass"`, `"earth_map"` |

Unknown or repeated overrides, unresolved required parameters, circular resources and circular prefab references are errors. [format.h](format.h) defines separate limits for nested blocks, files and resource references. File depth counts the root as level one.

Within each file, a dependency chain can contain up to 64 declarations (`SCENE_MAX_RESOURCE_DEPTH`). A material that references a texture whose color comes from a parameter uses three levels. Cached declarations count toward the same limit regardless of declaration order. The separate `max_depth` setting in `Render` controls the length of an iteratively traced light path.

## Groups and transforms

A `World` or `Group` contains shapes, media, groups and instances. A group lets several objects share a transform without creating a file. A transform belongs to its enclosing `Group`, `Instance`, `Shape`, `Medium` or `Boundary`.

The loader builds a bounding volume hierarchy (BVH) over the camera's shutter interval when a `World` or `Group` reaches `SCENE_BVH_MIN_OBJECTS` direct children. [format.h](format.h) sets the default to 32. To change it, set a compiler definition such as `/DSCENE_BVH_MIN_OBJECTS=64` and rebuild. Sampling targets stay separate. For example, the [sphere cluster](../../assets/prefabs/objects/sphere_cluster.prefab) in [Book 2](../../assets/scenes/book2.scene) lists each sphere explicitly. The console shows `World (BVH, 1000 objects)` above those spheres.

```text
Group {
    Translate 160 24 160
    Scale 80
    Rotate 162 0 1 0
    Instance "../prefabs/objects/bunny.prefab"
}
```

The listed transforms form the matrix product **T × S × R**. A point is rotated first, scaled next and translated last. Parent transforms apply outside child transforms. Each transform acts around the local origin.

| Directive | Meaning |
| --- | --- |
| `Translate x y z` | Offset along each axis |
| `Scale s` or `Scale x y z` | Uniform or per-axis scale, with no zero components |
| `Rotate degrees x y z` | Right-handed rotation around a nonzero axis |

A triple can also be a vector or a `vec3` parameter. For example, `Translate $offset` and `Rotate 45 [0 1 0]` are valid.

## Materials and textures

Declare `Material "name" : type { ... }` and refer to it on a shape with `material "name"` or a material parameter. Fields are required unless marked optional.

| Material | Fields |
| --- | --- |
| `lambertian` | `albedo` |
| `metal` | `albedo`, optional `fuzz` in [0, 1], default 0 |
| `dielectric` | Positive `ior`, optional RGB `absorption` coefficients, default black |
| `glossy` | `albedo`, `roughness` and `metallic` in [0, 1], `refractive` greater than −1. The renderer uses 1 + `refractive` as the index of refraction. |
| `diffuse_light` | `emission` |

An albedo or emission accepts a color, a named texture or the corresponding typed parameter.

```text
Texture "earth_map" : image { file "../textures/earthmap.jpg" }
Material "earth" : lambertian { albedo "earth_map" }
```

| Texture | Fields |
| --- | --- |
| `image` | `file` |
| `solid` | RGB `color` |
| `checker` | `even` and `odd` colors or textures, `scale` vector |
| `perlin` | `scale` vector and numeric `turbulence` |

## Geometry

Use `Shape : type { ... }`. Every visible shape needs a `material`.

| Shape | Geometry fields |
| --- | --- |
| `sphere` | `center`, positive `radius` |
| `moving_sphere` | `from`, `to` centers, increasing `time [start end]`, positive `radius` |
| `box` | `min` and `max` corners, increasing on each axis |
| `rectangle` | One constant coordinate, two increasing intervals and an axis-aligned unit `normal` |
| `mesh` | `file` pointing to a triangulated OBJ. Instances share a BVH per mesh file. |

For example, the light in [the Cornell box](../../assets/prefabs/rooms/cornell_box.prefab) faces down. A one-sided emitter uses its normal to determine the emitting side.

```text
Shape : rectangle {
    x [213 343]
    y 554
    z [227 332]
    normal [0 -1 0]
    material $ceiling_light
    importance_sample true
}
```

## Media

A `Medium : uniform` or `Medium : cloud` requires a positive `density`, an `albedo` and an invisible `Boundary`. A boundary uses the geometry fields of a sphere, box or closed OBJ mesh and has no surface material.

```text
Medium : uniform {
    density 0.2
    albedo [0.2 0.4 0.9]
    Boundary : sphere { center [0 0 0] radius 1 }
}
```

A [cloud](../../assets/prefabs/volumes/cloud.prefab) also requires a `Noise : perlin_worley` block with positive `frequency` and `coverage` in [0, 1]. Use `space world` (default) to evaluate the field in world coordinates. Use `space local` to move the field with the medium. The optional `HeightFade` block uses `min`, `max` and a positive `distance` in that same space. Density fades above and below the specified Y interval.

## Sampling and bounds

Set `importance_sample true` on a sphere, moving sphere, rectangle, box or a sphere/box boundary to register its transformed geometry as a sampling target. Emission and importance sampling are independent. Targets from all instances are combined into one list. With no targets, the renderer samples only the scattering distribution.

Attach one invisible `SamplingProxy` to a shape, group, instance or medium to sample a simpler volume. Use this for meshes. Proxy coordinates are already in world space. The loader computes `bounds` from the owner's geometry over the root shutter interval after applying all ancestor and local transforms. A proxy never changes the bounds or visibility of its owner.

```text
Instance "../prefabs/objects/bunny.prefab" {
    Translate 160 24 160
    Scale 80
    Rotate 162 0 1 0
    Set "surface" "crystal"
    SamplingProxy : sphere {
        center bounds.center
        radius bounds.center.y
    }
}
```

The sphere in this example touches the floor at Y = 0. Its center must be above the floor. A box proxy can use `SamplingProxy : box { min bounds.min max bounds.max }`. Literal values and parameters work too.

| Built-in | Value |
| --- | --- |
| `bounds.min`, `bounds.max` | Corners of the world-space axis-aligned bounding box |
| `bounds.center` | Midpoint of the corners |
| `bounds.size`, `bounds.extent` | Full dimensions and half dimensions |
| `bounds.min_extent`, `bounds.max_extent` | Smallest and largest half dimensions |
| `bounds.radius` | Half the box diagonal |

Vector properties accept a single `.x`, `.y` or `.z` suffix. These properties are available only in sampling proxies.

## Reading the console tree

The tree shows the resolved camera, render budget, declarations, transforms and geometry. `[override]` marks values supplied by a parent. `[sample]` marks an entry in the sampling list. For example, the demo's bunny branch ends with the following lines.

```text
|-- $surface = "crystal" [override]
|-- World
|   `-- Shape mesh -> "crystal"
|       `-- OBJ ../../models/bunny.obj (BVH)
`-- SamplingProxy sphere [184.866 120.247 170.665] radius 120.247 [sample]
```

In C++, include `scene/scene.h` and call `scenes::load(path)`. You can also pass a `scenes::render_overrides` value as the second argument. The returned scene owns its geometry and effective settings, plus a printable `graph` string. `targets` is null when no sampling targets were declared.

## Extending the loader

The parser reads each file once per load. Instances share the parsed tree and bind their own parameter values. Static tables use ordinary function pointers, so adding a new material or shape requires no runtime registration.

| File | Responsibility |
| --- | --- |
| [syntax.cpp](syntax.cpp) | Tokenization, source locations and parsing by grammar |
| [registry.cpp](registry.cpp) | Directive grammar, scene and prefab rules, required fields, allowed keys and duplicate checks |
| [resources.cpp](resources.cpp) | Parameter and resource resolution, property types and `bounds` lookups |
| [scene.cpp](scene.cpp) | File caching, traversal, instance scopes, construction order and the console tree |
| [handlers](handlers) | Schemas and constructors for settings, surfaces, geometry, transforms and media |

For a new material type, follow the `metal` entry in [surfaces.cpp](handlers/surfaces.cpp). Declare the fields, implement a function that takes the bound `properties`, and add one row to the material table. A field is required unless marked `optional`. Use `pigment` for a color or texture and `coordinate` for a scalar or interval. A nested directive has a null value type and its own handler. Repeated directives may occur many times, while `named` directives require distinct names.

Keep semantic checks such as valid radii or aligned normals in the constructor functions. Add a grammar entry only when introducing a new directive. Test a valid example and an invalid property in [scene_tests.cpp](../../tests/scene_tests.cpp).
