#pragma once
// The walks found and tested in ../../gaits-locked.json (24 varied simulated robots). In order: strides a second, middle hips' and rear hips' middle,
// reach to either side, lift of the thighs, how high a foot is raised, part of the time on the floor, hip and leg speed limit, arms, what the rear
// legs' lift adds, and their share of the foot's raise. Then how fast it goes in the simulation, mm or degrees a second;
// behind: how much later than the middle leg the rear leg on its side steps, in strides; lean: how far the leg across from a raised foot gives way;
// round: 1 = the foot rises and falls in an arc, less = up at once and down at the end;
// across: how much later the right middle leg steps than the left one.
#ifndef GAIT_TABLE
#define GAIT_TABLE static const                                       // the simulation's search changes the table
#endif
enum Style : uint8_t { USUAL = 0, HIGH_STEP = 1, STYLES };
// Found with ../sim/search.py, chosen and judged on other simulated robots with pick.py and rug.py. No high-step way of turning was good enough
// (about 1 degree a second), so that set turns as usual.
GAIT_TABLE Gait GAITS[STYLES][3] = {                                  // forward, backward, turning
  {{0.9433f, -14.205f,  9.398f, 11.378f, 41.281f, 16.657f, 0.5015f, 436.2f, 241.1f, -178.16f, 11.524f, 0.7444f, 39, .5f, 0, 1, .5f},
   {1.30f,   -16.32f,  23.09f,   9.36f,  41.13f,   8.00f,  0.51f,   266.3f, 387.8f, -179.85f, -0.09f,  1.13f,   38, .5f, 0, 1, .5f},
   {1.0138f, -19.530f,  6.697f,  5.908f, 21.771f, 16.654f, 0.5605f,  85.8f, 400.0f, -167.53f, 10.489f, 1.1917f, 10, .5f, 0, 1, .5f}},
  {{0.35f, -9.382f, 11.48f, 16.62f, 37.5f, 22.08f, 0.8578f, 129.3f, 120.0f, -172.6f, 20.0f, 0.6f, 14.0f, 0.3223f, 15.18f, 0.35f, 0.5f},      // high steps, one foot at a time: over an edge or cable of 5 mm
   {1.30f,   -16.32f,  23.09f,   9.36f,  41.13f,   8.00f,  0.51f,   266.3f, 387.8f, -179.85f, -0.09f,  1.13f,   38, .5f, 0, 1, .5f},
   {1.0138f, -19.530f,  6.697f,  5.908f, 21.771f, 16.654f, 0.5605f,  85.8f, 400.0f, -167.53f, 10.489f, 1.1917f, 10, .5f, 0, 1, .5f}}};
