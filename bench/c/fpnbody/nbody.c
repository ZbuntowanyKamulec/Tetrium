/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ZbuntowanyKamulec
 * N-body (the Sun and the four giant planets, symplectic Euler), NB_STEPS steps: the energy
 * before and after. */
#include "fpm.h"

#define PI 3.141592653589793
#define SOLAR_MASS (4 * PI * PI)
#define DAYS 365.24
#define NB 5
static struct body { double x, y, z, vx, vy, vz, m; } bd[NB] = {
    {0, 0, 0, 0, 0, 0, SOLAR_MASS},
    {4.84143144246472090e+00, -1.16032004402742839e+00, -1.03622044471123109e-01,
     1.66007664274403694e-03 * DAYS, 7.69901118419740425e-03 * DAYS, -6.90460016972063023e-05 * DAYS,
     9.54791938424326609e-04 * SOLAR_MASS},
    {8.34336671824457987e+00, 4.12479856412430479e+00, -4.03523417114321381e-01,
     -2.76742510726862411e-03 * DAYS, 4.99852801234917238e-03 * DAYS, 2.30417297573763929e-05 * DAYS,
     2.85885980666130812e-04 * SOLAR_MASS},
    {1.28943695621391310e+01, -1.51111514016986312e+01, -2.23307578892655734e-01,
     2.96460137564761618e-03 * DAYS, 2.37847173959480950e-03 * DAYS, -2.96589568540237556e-05 * DAYS,
     4.36624404335156298e-05 * SOLAR_MASS},
    {1.53796971148509165e+01, -2.59193146099879641e+01, 1.79258772950371181e-01,
     2.68067772490389322e-03 * DAYS, 1.62824170038242295e-03 * DAYS, -9.51592254519715870e-05 * DAYS,
     5.15138902046611451e-05 * SOLAR_MASS}};

static double energy(void)
{
    double e = 0.0;
    int i, j;
    for (i = 0; i < NB; i++) {
        struct body *b = &bd[i];
        e += 0.5 * b->m * (b->vx * b->vx + b->vy * b->vy + b->vz * b->vz);
        for (j = i + 1; j < NB; j++) {
            double dx = b->x - bd[j].x, dy = b->y - bd[j].y, dz = b->z - bd[j].z;
            e -= b->m * bd[j].m / fsqrt(dx * dx + dy * dy + dz * dz);
        }
    }
    return e;
}

static void advance(double dt)
{
    int i, j;
    for (i = 0; i < NB; i++)
        for (j = i + 1; j < NB; j++) {
            double dx = bd[i].x - bd[j].x, dy = bd[i].y - bd[j].y, dz = bd[i].z - bd[j].z;
            double d2 = dx * dx + dy * dy + dz * dz;
            double mag = dt / (d2 * fsqrt(d2));
            bd[i].vx -= dx * bd[j].m * mag; bd[i].vy -= dy * bd[j].m * mag; bd[i].vz -= dz * bd[j].m * mag;
            bd[j].vx += dx * bd[i].m * mag; bd[j].vy += dy * bd[i].m * mag; bd[j].vz += dz * bd[i].m * mag;
        }
    for (i = 0; i < NB; i++) {
        bd[i].x += dt * bd[i].vx; bd[i].y += dt * bd[i].vy; bd[i].z += dt * bd[i].vz;
    }
}

int main(void)
{
    int i;
    double px = 0, py = 0, pz = 0;

    fpinit();
    for (i = 0; i < NB; i++) {
        px += bd[i].vx * bd[i].m; py += bd[i].vy * bd[i].m; pz += bd[i].vz * bd[i].m;
    }
    bd[0].vx = -px / SOLAR_MASS; bd[0].vy = -py / SOLAR_MASS; bd[0].vz = -pz / SOLAR_MASS;
    pd("e0", energy());
    for (i = 0; i < NB_STEPS; i++) advance(0.01);
    pd("e1", energy());
    pd("jx", bd[1].x);
    return 0;
}
