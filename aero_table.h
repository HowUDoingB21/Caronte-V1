// aero_table.h - Generado por AeroSim Analyzer
// Aleta de control de la segunda etapa del T-03 (CFD)
// Metodo: spline_cl  Sref=0.00777 m2
// AOA [0.00, 27.34] deg  CL [0.00135, 0.85660]  N=32
#pragma once
#include <Arduino.h>

#define AERO_SREF    0.007770f
#define AERO_TABLE_N 32
#define AERO_CL_MIN  0.00134744f
#define AERO_CL_MAX  0.85659623f

static const float AERO_AOA_TABLE[AERO_TABLE_N] = {
    0.000000f, 1.197930f, 2.301545f, 3.375717f,
    4.386340f, 5.422874f, 6.269182f, 7.438670f,
    8.344418f, 9.298433f, 10.209382f, 11.104855f,
    11.941347f, 12.765408f, 13.690146f, 14.399105f,
    15.250018f, 16.061149f, 16.742878f, 17.518997f,
    18.398968f, 19.032796f, 19.687278f, 20.726754f,
    21.439656f, 22.053096f, 23.201462f, 23.790801f,
    24.358320f, 25.972262f, 26.409191f, 27.338677f
};

// Invierte CL -> AOA [deg] por interpolacion lineal
static inline float aero_cl_to_aoa(float cl) {
    if (cl <= AERO_CL_MIN) return AERO_AOA_TABLE[0];
    if (cl >= AERO_CL_MAX) return AERO_AOA_TABLE[AERO_TABLE_N-1];
    float t = (cl - AERO_CL_MIN) / (AERO_CL_MAX - AERO_CL_MIN)
              * (float)(AERO_TABLE_N - 1);
    int i   = (int)t;
    float f = t - (float)i;
    if (i >= AERO_TABLE_N-1) return AERO_AOA_TABLE[AERO_TABLE_N-1];
    return AERO_AOA_TABLE[i]*(1.0f-f) + AERO_AOA_TABLE[i+1]*f;
}

// Calcula AOA [deg] para producir force_N con presion dinamica q_Pa
static inline float aero_aoa_for_force(float force_N, float q_Pa) {
    if (q_Pa < 1.0f) return 0.0f;
    float cl_cmd = fabsf(force_N) / (q_Pa * AERO_SREF);
    return aero_cl_to_aoa(cl_cmd);
}
