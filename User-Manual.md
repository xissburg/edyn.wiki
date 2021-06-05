This document shows how `Edyn` can be used.

# Table of Contents

- [Introduction](#introduction)
- [Creating a scene](#creating-a-scene)
- [Modifying components](#modifying-components)
- [External components and systems](#external-components-and-systems)
- [Closest point calculation](#closest-point-calculation)

# Introduction

`Edyn` is a real-time physics simulation engine focused on constrained rigid body simulation. On top of that, it seeks to have the capacity to simulate very large worlds leveraging multithreading and distributed simulation.

It operates in conjunction with an `entt::registry` which makes it ideal for any ECS-oriented project that uses `EnTT`. One of the great advantages is that no weird conversions must be done to and from the registry and the usually object-oriented physics engine. All the relevant physics information is associated with the entity, i.e. the `edyn::present_position` and `edyn::present_orientation` can be obtained from the registry and used to render the entity or to do any other computations.

`Edyn` builds a graph where rigid bodies are nodes and constraints are edges and finds the [connected components](https://en.wikipedia.org/wiki/Component_(graph_theory)) in this graph to split up the rigid bodies and constraints in subsets which can be simulated in isolation because they do not interact with entities in other connected components. These connected components are also known as _islands_, and each island is simulated in a worker thread, inside an _island worker_. As constraints are created and destroyed (especially contact constraints), it checks if any connected components have merged or split and proceeds to destroy or create new islands. As such, no physics simulation is done in the main thread, as it seeks to offload as much work to the background threads as possible.

The main features include:
- Discrete collision detection using SAT. Collision detection APIs can be used in isolation.
- Shapes: 
  - Box. 
  - Cylinder. 
  - Sphere. 
  - Capsule.
  - Convex polyhedron.
  - Compound, which allows any of the above to be combined into a single shape which can be concave.
  - Concave triangle mesh using Voronoi regions to prevent internal edge collisions.
  - Paged triangle mesh which loads sub meshes on demand. To be used for large terrains.
- Constraints:
  - Contact: the most important constraint which prevents rigid bodies from penetrating. They're created internally in the narrow-phase collision detection. Unlike other physics engines, no special treatment is given to the contact constraint. It is handled like any other constraint type.
  - Distance constraint: keeps the distance between two points on the bodies constant.
  - Soft distance constraint: similar to distance constraint but it acts as a spring.
  - Generic constraint: allows individual degrees of freedom to be constrained.
  - Hinge constraint: constrains two bodies around an axis passing through a point.
  - Point constraint: constrains two bodies at a point.
  - Gravity constraint: applies gravitational force between two entities following Newton's law of gravitation.
  - Null constraint: a constraint that does nothing. It can be used to create an edge in the entity graph and ensure that two entities always live in the same island.
- Sequential-Impulses constraint solver.
- Raycasting.

# Creating a scene and running a simulation

Before setting up the physics scene, `edyn::init()` must be called to initialize some internals such as the worker threads. Then, `edyn::attach(registry)` must be called to make an `entt::registry` ready to be used for physics simulation. Finally, rigid bodies and constraints can be created in the registry. In the main loop of the application, `edyn::update(registry)` must be called to keep the registry updated with the latest physics state. Due to its multithreaded nature, the update function does not actually do any physics simulation, it basically does island management, and the islands actually run the simulation in separate threads.

```cpp
// Initialization.
entt::registry registry;
edyn::init();
edyn::attach(registry);

// Create floor
auto floor_def = edyn::rigidbody_def();
floor_def.kind = edyn::rigidbody_kind::rb_static;
floor_def.restitution = 1;
floor_def.friction = 0.5;
// Plane at the origin with normal point up.
floor_def.shape_opt = {edyn::plane_shape{{0, 1, 0}, 0}};
edyn::make_rigidbody(registry, floor_def);

// Create dynamic rigid body.
auto def = edyn::rigidbody_def();
def.friction = 0.8;
def.mass = 10;
def.restitution = 0;
// Box with 0.2 half-length in all dimensions.
def.shape_opt = {edyn::box_shape{0.2, 0.2, 0.2}};
// Set moment of inertia from mass and shape assigned previously.
def.update_inertia();
edyn::make_rigidbody(registry, def);

// Main loop.
while (true) {
    edyn::update(registry);
    // Do something with the physics components such as rendering.
}

// Finish.
edyn::detach(registry);
edyn::deinit();
```

All rigid bodies have the `edyn::position` and `edyn::orientation` components, however these should not be used for rendering or else the result will have noticeable stutter. That is because the simulation always runs in steps of fixed delta time and the data coming from different island workers might not be exactly synchronized to the same point in time. To ameliorate these issues, interpolation/extrapolation is done to align the state of all rigid bodies to the same point in time, and that state is available in the `edyn::present_position` and `edyn::present_orientation` components.

# Modifying components

Due to its multithreaded nature, changes to components in the main registry will not be automatically propagated to the island workers. Whenever a relevant component changes, it's important to notify `Edyn` about it.

# External components and systems

In most cases, running the logic that pertains to dynamic entities in the main thread and pushing changes to their islands is a rather wasteful choice. It also does not operate on the latest data nor it has the chance to run in every step of the simulation since the main thread is usually updated at a lower rate than the island worker (e.g. 60 Hz in the main thread vs 120 Hz in the island worker). For that reason, `Edyn` allows external systems to run in the island workers, before and after every step of the simulation. These external systems have access to the worker's private registry and can modify the entities directly. It may be desirable to have external components be present in the worker's registry as well. Components that are not `Edyn`'s own will not be shared with island workers automatically, since `Edyn` has no knowledge of them and will only share relevant internal components by default. These components can be declared to be shared explicitly.

# Closest point calculation

The collision detection APIs can be used independently. The `edyn::collide` function is overloaded for every pair of shape types and it calculates the closest points between them.

```cpp
// Calculate closest points between two boxes.
auto box = edyn::box_shape{edyn::vector3{0.5, 0.5, 0.5}};
auto ctx = edyn::collision_context{};
ctx.posA = edyn::vector3{0,0,0};
ctx.ornA = edyn::quaternion_identity;
ctx.posB = edyn::vector3{0, 2 * box.half_extents.y, 0};
ctx.ornB = edyn::quaternion_identity;
// If the shapes are farther away than `ctx.threshold`, no contact points will be generated.
ctx.threshold = 0.2;
auto result = edyn::collision_result{};
edyn::collide(box, box, ctx, result);
// `result` now contains the closest points.
```