This document shows how `Edyn` can be used.

# Table of Contents

- [Introduction](#introduction)
- [Creating a scene](#creating-a-scene)

# Introduction

`Edyn` is a real-time physics simulation engine focused on constrained rigid body simulation. On top of that, it seeks to have the capacity to simulate very large worlds leveraging multithreading and distributed simulation.

# Creating a scene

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
floor_def.shape_opt = {edyn::plane_shape{{0, 1, 0}, 0}};
edyn::make_rigidbody(registry, floor_def);

// Create dynamic rigid body.
auto def = edyn::rigidbody_def();
def.friction = 0.8;
def.mass = 10;
def.restitution = 0;
def.shape_opt = {edyn::box_shape{0.2, 0.2, 0.2}};
def.update_inertia(); // Set moment of inertia from mass and shape assigned previously.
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
