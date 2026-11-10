/* Particle Argon board support: see sn_argon.c. */
#pragma once

#include <stdbool.h>

/* Route the nRF52840's radio to the U.FL connector (true) or the PCB antenna. */
int sn_argon_antenna(bool ufl);
