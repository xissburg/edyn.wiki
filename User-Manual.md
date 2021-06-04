# User Manual

This document shows how _Edyn_ can be used.

# Table of Contents

- [Introduction](#introduction)
- [Creating a scene](#creating-a-scene)

# Introduction

_Edyn_ is a real-time physics simulation engine focused on constrained rigid body simulation.

# Creating a scene

Before anything, _Edyn_ must be initialized. First, `edyn::init()` must be called to initialize some internals such as the worker threads. Then, `edyn::attach(registry)` must be called to make an `entt::registry` ready to be used for physics simulation. Finally, rigid bodies and constraints can be created.
