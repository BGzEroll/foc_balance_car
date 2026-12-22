/* Smoke test only. export_hil.py writes the trained parameter set. */
#pragma once
#define ACTOR_WIDTH 32
#define ACTOR_HISTORY 0
#define ACTOR_TAG 0u
#define ACTOR_INPUTS (16 * (1 + ACTOR_HISTORY))
static const float w0[ACTOR_WIDTH * ACTOR_INPUTS], b0[ACTOR_WIDTH];
static const float w1[ACTOR_WIDTH * ACTOR_WIDTH], b1[ACTOR_WIDTH];
static const float w2[2 * ACTOR_WIDTH], b2[2];
