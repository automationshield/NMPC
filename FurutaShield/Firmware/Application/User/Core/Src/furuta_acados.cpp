/*
 * furuta_acados.cpp
 *
 *  Created on: 3. 6. 2026
 *      Author: ocuap
 */

#include "furuta_acados.h"

#include "CTRL_nmpc.hpp"
#include "MyDataTypes.hpp"
#include "arduino_wrapper.h"
namespace {
CTRL::NMPC g_nmpc;

uint8_t g_created = 0;
uint8_t g_initialized = 0;

int g_last_status = 0;
int g_feedback_status = -1;
int g_preparation_status = -1;

static plantState convertToPlantState(FurutaState x) {
    plantState ps;

    ps.theta0 = x.theta0;
    ps.dtheta0 = x.theta0_dot;
    ps.theta1 = x.theta1;
    ps.dtheta1 = x.theta1_dot;

    return ps;
}
} // namespace

extern "C" void FurutaAcados_Create(void) {
    if (g_created) {
        return;
    }

    CTRL::NMPC::Result result = g_nmpc.create();

    g_last_status = (int)result;

    if (result == CTRL::NMPC::SUCCESS) {
        g_created = 1;
    }
}

extern "C" void FurutaAcados_Initialize(FurutaState x) {
    if (!g_created) {
        FurutaAcados_Create();
    }

    if (!g_created) {
        return;
    }

    plantState ps = convertToPlantState(x);

    CTRL::NMPC::Result result = g_nmpc.initialize(&ps);

    g_last_status = (int)result;

    if (result == CTRL::NMPC::SUCCESS) {
        g_initialized = 1;
    }
}

extern "C" float FurutaAcados_Compute(FurutaState x) {
    float u = 0.0f;
    const uint32_t start_cycles = DWT->CYCCNT;
    /* Create the solver on first use if startup has not already created it. */
    if (!g_created) {
        CTRL::NMPC::Result create_result = g_nmpc.create();
        g_last_status = (int)create_result;

        if (create_result == CTRL::NMPC::SUCCESS) {
            g_created = 1;
        } else {
            g_created = 0;
            g_initialized = 0;
            return 0.0f;
        }
    }

    plantState ps = convertToPlantState(x);

    /* Initialize from the measured state on startup or after a solver failure. */
    if (!g_initialized) {
        CTRL::NMPC::Result init_result = g_nmpc.initialize(&ps);
        g_last_status = (int)init_result;

        if (init_result == CTRL::NMPC::SUCCESS) {
            g_initialized = 1;
        } else {
            g_initialized = 0;
            return 0.0f;
        }
    }

    CTRL::NMPC::Result cost_result = g_nmpc.updateRuntimeCost(&ps);
    g_last_status = (int)cost_result;

    if (cost_result != CTRL::NMPC::SUCCESS) {
        g_initialized = 0;
        return 0.0f;
    }

    /* Prepare the QP using the active weights and reference. */
    CTRL::NMPC::Result prep_result = g_nmpc.preparationStep();
    g_last_status = (int)prep_result;

    if (prep_result != CTRL::NMPC::SUCCESS) {
        /* The next call initializes the solver from a fresh measurement. */
        g_initialized = 0;
        return 0.0f;
    }
    const uint32_t prepared_cycles = DWT->CYCCNT;

    CTRL::NMPC::Result fb_result = g_nmpc.feedbackStep(&ps, &u);

    g_last_status = (int)fb_result;

    if (fb_result != CTRL::NMPC::SUCCESS) {
        g_initialized = 0;
        return 0.0f;
    }
    const uint32_t feedback_cycles = DWT->CYCCNT;

    Serial_printInt((prepared_cycles - start_cycles) / 480U);
    Serial_printStr(" ");
    Serial_printInt((feedback_cycles - prepared_cycles) / 480U);
    Serial_printStr(" ");

    return u;
}

extern "C" float FurutaAcados_Feedback(FurutaState x) {
    float u = 0.0f;
    plantState ps = convertToPlantState(x);

    CTRL::NMPC::Result fb_result = g_nmpc.feedbackStep(&ps, &u);
    g_feedback_status = g_nmpc.solverStatus();

    g_last_status = (int)fb_result;

    if (fb_result != CTRL::NMPC::SUCCESS) {
        g_initialized = 0;
        return 0.0f;
    }

    return u;
}

extern "C" void FurutaAcados_Preparation(FurutaState x) {
    plantState ps = convertToPlantState(x);

    /* Initialize from the measured state on startup or after a solver failure. */
    if (!g_initialized) {
        CTRL::NMPC::Result init_result = g_nmpc.initialize(&ps);
        g_last_status = (int)init_result;

        if (init_result == CTRL::NMPC::SUCCESS) {
            g_initialized = 1;
        } else {
            g_initialized = 0;
            return;
        }
    }

    CTRL::NMPC::Result cost_result = g_nmpc.updateRuntimeCost(&ps);
    g_last_status = (int)cost_result;

    if (cost_result != CTRL::NMPC::SUCCESS) {
        g_initialized = 0;
        return;
    }

    /* Prepare the QP using the active weights and reference. */
    CTRL::NMPC::Result prep_result = g_nmpc.preparationStep();
    g_preparation_status = g_nmpc.solverStatus();
    g_last_status = (int)prep_result;

    if (prep_result != CTRL::NMPC::SUCCESS) {
        return;
    }
}

extern "C" uint8_t FurutaAcados_IsCreated(void) {
    return g_created;
}

extern "C" uint8_t FurutaAcados_IsInitialized(void) {
    return g_initialized;
}

extern "C" int FurutaAcados_GetLastStatus(void) {
    return g_last_status;
}

extern "C" int FurutaAcados_GetFeedbackStatus(void) {
    return g_feedback_status;
}

extern "C" int FurutaAcados_GetPreparationStatus(void) {
    return g_preparation_status;
}

extern "C" int FurutaAcados_GetCostMode(void) {
    return g_nmpc.costMode();
}
extern "C" const NmpcQpMetrics *FurutaAcados_GetQpMetrics(void) {
    return g_nmpc.qpMetrics();
}
extern "C" int FurutaAcados_GetHorizon(void) {
    return g_nmpc.horizon();
}
