# Scene Specification (6 viewer scenes)

Header `include/PhysicsViewer/Scenes.h` is authoritative for `SceneId`/`SceneConfig`. No header changes proposed; if extended, add fields there.

## Scene registry contract

`SceneConfig { SceneId scene; uint32_t bodyCount; float gravity=-9.81f; bool enableSleeping=true; }`. Proposed extension (header authoritative): add `const char* name`, `const char* description`, `void (*setup)(JPH::PhysicsSystem&)`, `glm::vec3 camPos/camTarget`, `float camFov=45`, `uint32_t bodyMin/bodyMax`. Setup runs once at scene load. No RNG (or fixed seed 0x1234). Ground is static body at y=0 unless noted. Units meters. Fixed timestep 1/60 s, 1 substep. Gravity (0,-9.81,0).

## Scenes

### 1. mixed_primitives (Mixed Primitives)
id `mixed_primitives`. One of every primitive shape resting on ground.
Ground: box 20x0.2x20 at (0,-0.1,0).
Bodies (12 dynamic + 2 static):
- sphere r=0.5 at (0,2,0)
- box 1x1x1 at (2,2,0)
- capsule half=0.5 r=0.3 at (4,2,0)
- tapered capsule half=0.5 rTop=0.4 rBot=0.2 at (6,2,0)
- cylinder half=0.5 r=0.4 at (8,2,0)
- convex hull (8-vert box) at (10,2,0)
- mesh (unit cube) at (0,4,0) decorated=true
- compound (sphere+box) at (2,4,0)
- soft body cloth 8x8 at (4,4,0)
- box 0.5^3 x3 stack at (6,0.25..1.25,0)
- heightfield 4x4 patch at (8,0.1,0) static
- sphere r=0.2 at (10,0.5,0)
Camera pos (12,8,12) target (5,2,0) fov 45.
Expected ~14 bodies; shapes sphere,box,capsule,tapered capsule,cylinder,convex hull,mesh,compound,soft body,heightfield. Contacts: primitives vs ground; mesh vs sphere.

### 2. box_stack (Box Stack)
id `box_stack`. Pyramid of boxes for contact stability.
Ground box 20x0.2x20. Bodies: 55 boxes 0.5^3, triangular pyramid levels 0..9, positions (i*0.55, (lvl+0.5)*0.5, j*0.55), density 1000.
Camera pos (8,6,8) target (2.5,3,2.5) fov 45.
Expected 55 dynamic + 1 static. Shapes: box. Contacts: box-box, box-ground. Overlays: AABB, COM, velocity arrows during settle.

### 3. compound_hull (Compound Hull)
id `compound_hull`. Compound shapes and convex hulls colliding.
Ground box. Bodies (8 dynamic): compound L-shape (two boxes) at x=-2,0,2,4 y=1; convex hull tetrahedron at same x y=3.
Camera pos (6,5,6) target (1,2,0) fov 45.
Expected 8 dynamic. Shapes: compound, convex hull. Contacts: hull-hull, compound-ground.

### 4. constraints (Constraints)
id `constraints`. Joints rope + hinge.
Ground box. Bodies (5 dynamic spheres r=0.2 chained by distance constraints along x at y=2: x=-2,-1,0,1,2; static anchor at (3,2,0) with hinge to last sphere).
Camera pos (4,4,4) target (0,2,0) fov 45.
Expected 5 dynamic + 1 static. Shapes: sphere. Constraint lines visible overlay. Contacts: sphere-ground.

### 5. mesh_heightfield (Mesh Heightfield)
id `mesh_heightfield`. Mesh + heightfield terrain.
Ground: heightfield 32x32 at (0,0,0) size 20x20, heights sine wave. Bodies (10 dynamic): 4 mesh (unit sphere mesh) at (i*2-4,5,j*2-4) for i,j in {0,1}; 6 boxes 0.5^3 at scattered positions.
Camera pos (15,10,15) target (0,2,0) fov 45.
Expected 10 dynamic. Shapes: mesh, heightfield, box, sphere. Contacts: mesh-heightfield.

### 6. soft_body (Soft Body)
id `soft_body`. Cloth soft body dropping on box.
Ground box. Bodies: soft body cloth 16x16 at (0,5,0); static box 2x0.5x2 at (0,1,0).
Camera pos (8,6,8) target (0,3,0) fov 45.
Expected 1 soft body + 1 static. Shapes: soft body, box. Contacts: soft body-box.

## Coverage matrix

| Shape | scenes |
|---|---|
| sphere | mixed_primitives, constraints, mesh_heightfield |
| box | all |
| capsule | mixed_primitives |
| tapered capsule | mixed_primitives |
| cylinder | mixed_primitives |
| convex hull | mixed_primitives, compound_hull |
| mesh | mixed_primitives, mesh_heightfield |
| heightfield | mixed_primitives, mesh_heightfield |
| compound | mixed_primitives, compound_hull |
| decorated | mixed_primitives |
| soft body | mixed_primitives, soft_body |

Overlays: solid (all), wireframe (box_stack), AABB (box_stack), COM (compound_hull), velocity arrows (box_stack), contacts+normals (constraints), constraints (constraints).

## Determinism notes
Fixed timestep 1/60 s, 1 substep. No RNG; positions hardcoded. Avoid `std::unordered_map` iteration; use sorted vectors/fixed arrays. Scene setup order by body id. Same platform => bit-identical. `--frames 120 --headless` yields bit-identical PNG between runs.

## PNG completeness expectations
- mixed_primitives: >10% non-bg pixels, all shapes visible, overlay panel visible.
- box_stack: >15% non-bg, grid visible.
- compound_hull: >8%, hulls visible.
- constraints: >5%, constraint lines visible.
- mesh_heightfield: >12%, terrain visible.
- soft_body: >8%, cloth visible.
Validation focus: descriptor updates, dynamic buffers, resize.

## Summary table

| id | shapes | bodies | overlays | validation focus |
|---|---|---|---|---|
| mixed_primitives | all primitives | ~14 | solid | coverage |
| box_stack | box | ~55 | wireframe,AABB,vel | stability |
| compound_hull | compound,convex hull | ~8 | COM | compound |
| constraints | sphere | ~6 | contacts,constraints | joints |
| mesh_heightfield | mesh,heightfield,box,sphere | ~10 | solid | mesh |
| soft_body | soft body,box | ~2 | solid | soft body |
