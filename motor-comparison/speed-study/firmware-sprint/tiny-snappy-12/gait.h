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
enum Style : uint8_t { USUAL = 0, HIGH_STEP = 1, GENTLE_WALK = 2, SPRINT = 3, STYLES };
// Found with ../sim/search.py, chosen and judged on other simulated robots with pick.py and rug.py. No high-step way of turning was good enough
// (about 1 degree a second), so that set turns as usual.
GAIT_TABLE Gait GAITS[STYLES][3] = {                                  // forward, backward, turning
  {{0.9433f, -14.205f,  9.398f, 11.378f, 41.281f, 16.657f, 0.5015f, 436.2f, 241.1f, -178.16f, 11.524f, 0.7444f, 39, .5f, 0, 1, .5f},
   {1.30f,   -16.32f,  23.09f,   9.36f,  41.13f,   8.00f,  0.51f,   266.3f, 387.8f, -179.85f, -0.09f,  1.13f,   38, .5f, 0, 1, .5f},
   {1.0138f, -19.530f,  6.697f,  5.908f, 21.771f, 16.654f, 0.5605f,  85.8f, 400.0f, -167.53f, 10.489f, 1.1917f, 10, .5f, 0, 1, .5f}},
  {{0.35f, -9.382f, 11.48f, 16.62f, 37.5f, 22.08f, 0.8578f, 129.3f, 120.0f, -172.6f, 20.0f, 0.6f, 14.0f, 0.3223f, 15.18f, 0.35f, 0.5f},      // high steps, one foot at a time: over an edge or cable of 5 mm
   {1.30f,   -16.32f,  23.09f,   9.36f,  41.13f,   8.00f,  0.51f,   266.3f, 387.8f, -179.85f, -0.09f,  1.13f,   38, .5f, 0, 1, .5f},
   {1.0138f, -19.530f,  6.697f,  5.908f, 21.771f, 16.654f, 0.5605f,  85.8f, 400.0f, -167.53f, 10.489f, 1.1917f, 10, .5f, 0, 1, .5f}},
  {{0.803291f, -13.9329f, 22.9054f, 11.7025f, 37.154f, 16.7641f, 0.679931f, 395.448f, 134.406f, -175.339f, 24.5673f, 0.88652f, 32.6007f, 0.113316f, 12.3006f, 0.744713f, 0.506089f, 1.8f, 0.196032f, 0.0f, 0.123295f, 1654.46f, 2.78773f},   // GENTLE_WALK: the peak of the current was the goal, not speed. Fields as in motion.h
   {0.5f, -13.2259f, 16.85f, 12.4375f, 39.0082f, 6.0f, 0.500862f, 131.008f, 331.949f, -180.0f, -5.52676f, 1.16058f, 14.7296f, 0.546621f, 2.94729f, 0.900485f, 0.503753f, 0.888404f, 0.108576f, 0.110414f, 0.152992f, 1894.01f, 2.69434f},
   {0.808489f, -20.0461f, 12.9858f, 5.52766f, 29.7259f, 14.5047f, 0.505985f, 247.847f, 225.088f, -180.0f, 6.34283f, 1.095f, 4.82948f, 0.499836f, -4.0f, 0.807041f, 0.472061f, 0.4f, -0.0830366f, 0.0f, 0.200499f, 1760.55f, 3.03997f}},
  {{2.276372f, -16.33312f, 23.77813f, 18.19639f, 50.02544f, 16.32075f, 0.685146f, 364.75f, 400.0f, -176.9633f, 8.0959f, 0.840906f, 130, 0.207844f, 4.535888f, 0.426536f, 0.50909f, 1.205809f, 0.073667f, 0.464067f, 0, 0, 2.6f},   // SPRINT
   {1.30f,   -16.32f,  23.09f,   9.36f,  41.13f,   8.00f,  0.51f,   266.3f, 387.8f, -179.85f, -0.09f,  1.13f,   38, .5f, 0, 1, .5f},
   {1.0138f, -19.530f,  6.697f,  5.908f, 21.771f, 16.654f, 0.5605f,  85.8f, 400.0f, -167.53f, 10.489f, 1.1917f, 10, .5f, 0, 1, .5f}}
};
