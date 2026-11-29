# Newton 1.53 compatibility layer (vendored)

Julio Jerez's Newton Game Dynamics 1.53 API, implemented on top of a
self-contained copy of the Newton 4 core. HPL1Engine was written against the
1.53 API, which only ever shipped as closed, mostly 32-bit binaries.

- Upstream: https://github.com/JulioJerez/newton-dynamics
- Path: `newton-4.00/applications/toolsAndWrapers/newton-1.53`
- Commit: `294f27f6cde10c3c269041c3c4944cefb0480dbf`
- Licence: zlib (see `LICENSE`, copied from the repository root)

## What was copied

Everything in that directory except `demos/` (23 MB of tutorials) and the
upstream `CMakeLists.txt` (MSVC-only). Our own `CMakeLists.txt` replaces it.

- top-level `Newton*.cpp/.h`, `newtonWorld`, `newtonStdafx`: the 1.53 API
- `joints/`: the 1.53 joint types
- `newton-4/source/`: the Newton 4 core

## Local changes

The layer is incomplete for HPL1Engine's needs; we finish it here. **These
changes are local to this fork and are never sent upstream.** Each one is
marked with an `// HPL1Engine:` comment and logged in PenumbraOverture's
`FIXES.md`.

Where Newton 4 defaults and real 1.53 behaviour disagree, we choose 1.53
behaviour, to keep the game's physics feel.

1. GCC portability (no behaviour change):
   - `NewtonUtils.h`: `_finite`/`_isnan` (MSVC-only) replaced with
     `std::isfinite`/`std::isnan` (only compiled when `_DEBUG` is defined).
   - `NewtonVehicle.cpp`: removed an extra class qualifier on
     `PostTransformUpdate` inside the class body.
   - `joints/NewtonJoints.cpp`: the new joint user data is put in a local
     before `SetUserData`, which takes a non-const reference.
2. Matrix copy overrun on GCC/Clang (memory corruption, real bug):
   `ndMatrix(const ndFloat32*)` in `newton-4/source/ndMatrix.h`,
   `NewtonBodyGetMatrix` and `NewtonConvexHullModifierGetMatrix` copied
   `sizeof(ndMatrix)/sizeof(ndFloat32)` floats. Under the Itanium C++ ABI
   (GCC, Clang) `ndMatrix` is 96 bytes with `m_front` at offset 16, because
   it and its `ndVector` members share the empty base `ndClassAlloc`; MSVC
   lays it out as 64 bytes. So 24 floats were copied instead of 16, writing
   past the matrix or the caller's 16-float buffer. Now exactly 16.
3. Per-body freeze thresholds: `NewtonBody.h` adds `ndNewtonBodyDynamic`
   (used by `NewtonCreateBody`), which applies the speed^2/omega^2 limits from
   `NewtonBodySetFreezeTreshold` in `EvaluateSleepState`. In the core,
   `ndBodyDynamic::EvaluateSleepState` moved from private to protected so the
   subclass can call it.
4. `NewtonHPL1Engine.cpp` (new) and a block at the end of `Newton.h`: the 12
   1.53 functions HPL1Engine calls that the layer declared without defining:
   `NewtonCollisionCollide`, `NewtonBall/Hinge/Slider/CorkscrewGetJointForce`,
   `NewtonBallGetJointAngle/Omega`, `NewtonMaterialGetContactForce`,
   `NewtonBodySetFreezeTreshold`, `NewtonSetSolverModel`,
   `NewtonSetFrictionModel`, `NewtonMaterialSetContinuousCollisionMode`.
5. Stubs and behaviour fixes (Phase 5, step 5):
   - `NewtonBodyGetSleepingState` returned 1 for sleeping; 1.53 returns 1
     for active. Inverted.
   - `NewtonAddBodyImpulse` (was empty): 1.53's "change the velocity of this
     point by this much" impulse, from 2.36's `dgBody::AddImpulse`.
   - `NewtonWorldFreezeBody` (was empty): clears velocity and sleeps the body.
   - `NewtonHinge/Slider/CorkscrewCalculateStop*` (returned 0): 1.53/2.36's
     formulas, in `NewtonDeprecated.cpp`.
   - `NewtonBallSetConeLimits`: uses the given cone axis (was ignored), with
     1.53's thresholds and clamps.
   - `NewtonBodySet/GetContinuousCollisionMode`: the flag is stored on the
     body and reported back (used by item 16 since then).

6. Joint limit callbacks (Phase 5, step 6): the hinge, slider and corkscrew
   wrappers called HPL1's callback but ignored what it returned, so no door,
   lever, drawer or screw limit had any effect. Now, as in 1.53/2.36, a
   non-zero return adds one row along the pin after the base rows (angular
   for the hinge, linear for the slider; corkscrew bit 0 = linear row from
   `desc[0]`, bit 1 = angular row from `desc[1]`), with the callback's
   acceleration and its min/max force as bounds. The defaults are
   unbounded (were ±1e-20). The joint's angle/position are refreshed before
   the callback. Helpers in `joints/NewtonHPL1Joints.h`.
7. Contacts and the world update (Phase 5, step 7):
   - Contacts pick their material from the two bodies' 1.53 material groups
     (`newtonWorld.cpp`). The core looked it up by shape user ids, which the
     layer never set, so every contact used the default material and no
     HPL1 contact callback ever ran. Pairs with group 0 get their own
     material too.
   - The core is built with `D_USE_THREAD_EMULATION` and one thread, so
     `NewtonUpdate` runs on the calling thread, as in 1.53, and a pair's
     begin/process/end callbacks run back to back. (`ndThreadPool.h`: the
     emulation branch of `ParallelExecute` was fixed to compile.)
   - One substep per update instead of 3.
   - The standard solver instead of SIMD8, which mixed up the rows of
     constraints with different row counts in one batch.
   - `ndScene.cpp`: a pair rejected by the begin callback drops its
     contacts; contacts of moving pairs are recomputed every step (no
     contact cache, `HPL1_CONTACT_CACHE`).
   - Elasticity clamped to 0.01..2, as in 1.53 (was 0..1).
8. Linking into HPL1Engine (Phase 5, step 8):
   - `NewtonDestroyJoint`, `NewtonJointGetCollisionState` and
     `NewtonJointGetStiffness` only existed inside `#if 0`; defined in
     `NewtonHPL1Engine.cpp`. `NewtonJointSetCollisionState` asserted and
     did nothing; it now sets the joint's collidable flag.
     `NewtonJointSetStiffness` stores the value (default 0.9, as in 1.53)
     so it can be read back; it has no effect on Newton 4.
   - `Newton.h` includes `<stddef.h>` for `size_t`.
9. Safety (Phase 6): `ndNewtonWorld::GuardBodies`, run after each update.
   - 1.53's world box. `NewtonSetWorldSize` was ignored; the layer now keeps
     the box (default +-100, as at 1.53 world creation) and, as 1.53 did,
     disables a body whose bounding box leaves it: velocity zeroed and put to
     sleep, again each update while it stays outside. Without it, a thrown
     object flew on for ever (the boat lamp in level 1).
   - NaN guard: a body whose matrix or velocity becomes NaN/inf is put back
     at its last valid matrix and stopped, with one message on stderr.
10. Spin cap (Phase 6): `ndBodyKinematic::IntegrateVelocity` never turns a
    body more than 45 degrees in one step, shrinking its angular velocity by
    0.8 until it fits, as Newton 2.x's `dgBody::IntegrateVelocity` did (and,
    we assume, 1.53). Newton 4 only asserts this in debug builds. Without it
    Penumbra's grab damping, which overshoots on a thin body, made the boat
    lamp spin up without bound and fly away. Only bodies spinning faster
    than about 47 rad/s at 60 Hz are affected.
11. Level mesh faces as 1.53 (Phase 6), measured against the original 1.53
    library: `ndShapeConvexPolygon::CalculateContactToConvexHullDescrete`
    treats each face as a plate with no thickness and no skirt and always
    runs the convex-convex test against it (GJK/EPA). The contact normal is
    the shortest way off that plate, whichever side the body's centre is on;
    when it points through the face or within about 85 degrees of the face
    plane (normal . face normal < 0.09), the face makes no contact. Newton 4
    culled faces by the body's centre and otherwise pushed along the face
    normal, so the boat lamp's rod, whose hook pokes 4 mm out of the side of
    its ceiling beam, was shoved sideways to its 30 degree cone limit. On
    about 1,100 random box poses against a face, the layer now agrees with
    1.53 on whether there is a contact 99% of the time (82% before), and
    where both touch the median normal is the same. This replaces an earlier
    guess that skipped a face when the body could leave it sideways across
    an edge.
12. Sleeping as in 1.53 (Phase 6), measured against the original 1.53
    library: `ndNewtonBodyDynamic` (NewtonBody.h) rests a body when its
    velocity at the start of the step and its solved acceleration are under
    limits derived from `NewtonBodySetFreezeTreshold` (speed^2 and omega^2
    under 0.022 * max(t, 0.1), accel^2 and alpha^2 under 2.64 * max(t, 0.01);
    1.53's default t is 0.01; `framesCount` has no effect). When its whole
    island is quiet the body rests without taking the step and keeps its
    velocity; Newton 4 zeroed the velocity, so the boat lamp stopped dead.
    `NewtonWorldUnfreezeBody` only wakes a body, `NewtonBodySetVelocity` and
    `SetOmega` don't wake a resting body but make an awake one take its next
    step, and `NewtonWorldFreezeBody` keeps the velocity. In the core,
    `ndDynamicsUpdate::DetermineSleepStates` calls a new virtual
    `ndBodyKinematic::OnIslandRest` (zeroing the velocities by default)
    instead of zeroing them itself.
13. `NewtonBodySetMatrix` (NewtonBody.cpp) makes the rotation orthonormal
    as 1.53 did: front normalised, right = front x up (normalised), up =
    right x front, checked against the original library. HPL1 passes scaled
    matrices for map nodes that carry a scale; kept as given, the boat
    cabin's notebook was shrunk to a few millimetres.
14. Push-out of overlapping bodies (`ndContact::JacobianContactDerivative`),
    measured against the original 1.53 library: no push below 1/128 m of
    overlap, then 10 * softness (1.0 m/s per metre for the default 0.1)
    beyond it. Newton 4 started at about 1/512 m and pushed five times as
    hard (stiffness 50), and the speed stayed on the body, so props popped
    out of each other and the lamp's rod was thrown out of its beam.
15. Resting bodies joined to awake ones (`ndNewtonWorld::WakeJoinedBodies`,
    newtonWorld.cpp): before each update, a resting dynamic body jointed to
    an awake dynamic body is woken, as the 1.53 library does. HPL1 rests a
    body sitting at a joint limit (`LimitAutoSleep`) after every step; Newton
    4 then dragged it along through the joint but left it marked asleep and
    never called its transform callback, so the outside hatch's wheel stayed
    behind on screen while the hatch opened.
16. Continuous collision (`ndNewtonWorld::Update`, newtonWorld.cpp), as
    1.53. HPL1 turns it on for every object body and material pair, and the
    original library honours it: a can-sized cylinder fired at a level wall
    bounces off at any speed up to 50 m/s, where Newton 4 (no continuous
    collision in its world step) let it through from 5 m/s, so fast-swung
    or thrown props passed through walls. Before each update, every awake
    body with the switch on that moves more than a quarter of its smallest
    radius in the step (2.36's rule) is swept along its velocity with Newton
    4's shape cast (compound shapes part by part), against bodies whose
    material pair has the switch on (`NewtonMaterialSetContinuousCollisionMode`,
    stored in `ndMaterial::m_userFlags`) and that it collides with. If it
    would hit something during the step, the world takes the step in two
    parts, split at the moment of impact, so the contact, its bounce and
    HPL1's contact callbacks happen as usual; at most 8 parts per update,
    as 2.36. A hit closer than 1 mm is left to the step's normal contact.
    Steps with nothing about to be hit are unchanged. Differences from
    1.53: it splits the whole world's step rather than only the fast body's
    island, it sweeps without the body's spin, and it does not catch level
    faces from behind (1.53 does). Rebound speeds match 2.36's within 1%;
    1.53's are up to 12% lower at 5 to 20 m/s.
17. `NewtonConvexCollisionCalculateInertialMatrix` (NewtonCollision.cpp)
    returns the inertia about the shape's centre of mass, as 1.53 (and as
    `NewtonBodySetMassMatrix` expects). Newton 4 gives it about the shape's
    origin, so a collider offset from its body (or a compound) was harder
    to rotate: 1.85 times about the spin axis for the mine's hatch tool,
    up to 19 times about other axes. Not copied from 1.53: its inertia is
    wrong for small shapes (boxes under 0.001 m^3 are divided by 0.001
    instead of their volume, cylinders under about 7.5 cm radius get
    unrelated values, a 3 cm sphere gets none). This layer, like 2.36,
    computes them correctly.
18. Ray and shape casts through a deep broadphase tree (`ndScene::RayCast`,
    `ndScene::ConvexCast`, `ndSceneTraversalStack` in ndScene.h). Bodies
    added between updates are inserted into the tree one by one, and the
    tree is only rebalanced in the next update. HPL1 builds its AI node
    graph with many ray casts while a map loads, before the first update,
    so the tree can then be hundreds of levels deep. The ray walk kept its
    stack in fixed 256-entry arrays and wrote past them (crash entering the
    spider caves, level01_12). The stack now keeps 256 entries inline and
    moves to the heap when it needs more. No change to what a cast hits.

19. Bodies made static and dynamic again with their joints in place
    (`NewtonBodySetFullMassMatrix` in NewtonBody.cpp and NewtonBody.h, `ndNewtonWorld::OnInitSkeleton`
    in newtonWorld.cpp, small additions to `ndWorld.h` and
    `ndSkeletonContainer.h`), as 1.53. HPL1's stick areas set an attached
    body's mass to 0 and back; the mine cable in level01_10 is a chain of ten
    ball-jointed bodies plugged in by either end. Three Newton 4 problems:
    - Newton 4 groups jointed bodies into skeletons (static bodies are their
      roots) and only rebuilds them when a joint is added or removed, so after
      the mass change the chain was solved as if the plugged-in end were still
      free and the other end couldn't be dragged. The skeletons are now rebuilt
      whenever a jointed body changes between static and dynamic.
    - With the end static and the cable lying on the floor against its cone
      limits, the skeleton's contact and limit rows gave a matrix that isn't
      positive definite and the solve returned forces of about 1e14 (the whole
      chain NaN). The layer had switched Newton 4's auto regularization off to
      keep its own regularizer; its fallback that stiffens the diagonal of only
      such matrices (`RegularizeLcp`) is now on again, and the regularizer is
      unchanged. Matrices that pass the test are solved exactly as before (the
      storage-room crane comparison gives identical numbers).
    - With one end plugged in and the cable pulled taut between the two
      sockets (5.7 m apart, 0.8 m above the floor, cable about 6.6 m), the
      skeleton's exact solve has no solution: it returned forces of about
      1e14 and the whole cable went NaN and flew off the map, sometimes
      without the player touching it. 1.53 has no exact chain solver; its
      joints give a little instead (on the original library one joint opens
      about 0.66 m with both ends plugged in). So while any body in a jointed
      group has been made static at runtime (`m_madeStatic` on
      `ndNewtonBodyDynamic`), the group's joints use Newton 4's iterative
      solver (`m_jointIterativeSoft`), and go back to the skeleton solver
      when the body is dynamic again. Bodies static from creation and all
      other joints keep the skeleton, so nothing else changes.
    Measured against the original 1.53 library with a copy of the cable in
    the real map positions (both sockets, the floor, the -15 degree layout):
    dragging the second end, it keeps within 4 to 5 cm of the hand on 1.53
    and 3 to 6 cm here, whichever end is plugged in first; before, it stayed
    put or flew off as NaN.
20. Joint stop rows with a contact in the same step (`HPL1CallbackRows` in
    `joints/NewtonHPL1Joints.h`, used by the slider, hinge and corkscrew), as
    1.53. HPL1's limit callbacks ask for a stop acceleration of about
    -speed / dt. 1.53 solves a step once, so the row changes the joint's
    speed by accel * dt. Newton 4 splits the solve into 4 substeps and gave a
    motor row the same acceleration in each, so when a contact stopped the
    body in the first substep the stop row kept pushing for the other three
    and threw it back out: the desk in level01_18 has two drawers whose backs
    meet the wall trim about 2 mm past their closed stop, and they bounced
    back at about 85% of their closing speed (1.53: the contact's own
    elasticity, 10% with 0.1). The row now aims at the speed 1.53 would end
    the step with (speed at the start + accel * dt), and each substep asks
    for what is still missing over the time left. Alone, that is the same
    constant acceleration as before.
21. Ray casts past a level mesh with no faces (`ForAllSectorsRayHit` in
    `ndAabbPolygonSoup.cpp`). A tree collision built with no faces has no
    node array; the other tree walks already checked for that, the ray walk
    didn't and read through a null pointer. Loading a save in level01_15
    (Lake Utuqao) casts the player's pick ray from the origin before the
    camera is placed, through such a mesh's box, and crashed. The ray now
    skips an empty tree, which has nothing to hit.

## Test

`tests/newton153_test.cpp` is a headless test of the layer as HPL1Engine
uses it: 91 checks covering buffers, shape collision, joint readouts and
stop helpers, sleeping/impulse/freeze, ball cone limits, HPL1-style joint
limit callbacks, materials and contact callbacks, joint utilities, and
the world box, NaN guard, spin cap, level meshes, continuous
collision, the inertia of offset shapes, ray casts before the first
update and past an empty level mesh, a chain with one end made static (the mine cable) and a slider
meeting its stop and a wall in one step (the Shaft 12 drawers). It
draws nothing, so it runs the same on any machine. From the build folder:

```sh
make newton153_test && ./HPL1Engine/external/newton-1.53/newton153_test
```

Exit code 0 means every check passed; each check prints PASS or FAIL.

The same test also builds 32-bit against the original 1.53 library
(`libNewton.a` from the old prebuilt dependencies bundle, not in any repo),
which is how the 1.53 behaviour it expects was measured. The original passes
every check except the three safety nets this layer adds (world-box stop
and the NaN guard). Test only: the game stays 64-bit.

```sh
g++ -m32 -include cstddef tests/newton153_test.cpp -I dependencies/include \
    dependencies/lib/linux/libNewton.a -lpthread -o newton153_test_original
```
