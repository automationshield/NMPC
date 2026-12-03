/* Build-time QP backend selection; applies to NMPC only, never to MHE. */
#pragma once
/* PC comparison overrides; defaults preserve the existing firmware exactly. */
#ifndef DEF_NMPC_EXACT_HESSIAN
#define DEF_NMPC_EXACT_HESSIAN 1
#endif
#ifndef DEF_NMPC_INTEGRATION_STEPS
#define DEF_NMPC_INTEGRATION_STEPS 4
#endif
#if DEF_NMPC_INTEGRATION_STEPS < 1
#error "NMPC integration needs at least one substep"
#endif
#ifndef DEF_NMPC_LEAPC_WEIGHTS
#define DEF_NMPC_LEAPC_WEIGHTS 0
#endif
#ifndef DEF_NMPC_LEAPC_SHARED
#define DEF_NMPC_LEAPC_SHARED 0
#endif
#if DEF_NMPC_LEAPC_SHARED && !DEF_NMPC_LEAPC_WEIGHTS
#error "Shared leap-c cost requires leap-c weights"
#endif
#ifndef DEF_NMPC_HORIZON
#define DEF_NMPC_HORIZON 10
#endif
#if DEF_NMPC_HORIZON < 10 || DEF_NMPC_HORIZON > 30
#error "Supported NMPC prediction horizon is 10..30 intervals"
#endif
#ifndef DEF_NMPC_BOOT_PRIME
#define DEF_NMPC_BOOT_PRIME 0
#endif
#ifndef DEF_NMPC_QP_BENCHMARK
#define DEF_NMPC_QP_BENCHMARK 0
#endif

#ifndef DEF_NMPC_QP_PROFILE
#define DEF_NMPC_QP_PROFILE 0
#endif
#if DEF_NMPC_QP_PROFILE == 0
#define NMPC_QP_PLAN FULL_CONDENSING_HPIPM
#define NMPC_QP_NAME "hpipm_full"
#define NMPC_QP_HPIPM 1
#define NMPC_QP_PARTIAL 0
#elif DEF_NMPC_QP_PROFILE == 1
#define NMPC_QP_PLAN PARTIAL_CONDENSING_HPIPM
#define NMPC_QP_NAME "hpipm_partial"
#define NMPC_QP_HPIPM 1
#define NMPC_QP_PARTIAL 1
#elif DEF_NMPC_QP_PROFILE == 2
#define NMPC_QP_PLAN FULL_CONDENSING_QPOASES
#define NMPC_QP_NAME "qpoases_full"
#define NMPC_QP_HPIPM 0
#define NMPC_QP_PARTIAL 0
#elif DEF_NMPC_QP_PROFILE == 3
#define NMPC_QP_PLAN FULL_CONDENSING_DAQP
#define NMPC_QP_NAME "daqp_full"
#define NMPC_QP_HPIPM 0
#define NMPC_QP_PARTIAL 0
#elif DEF_NMPC_QP_PROFILE == 4
#define NMPC_QP_PLAN PARTIAL_CONDENSING_OSQP
#define NMPC_QP_NAME "osqp_partial"
#define NMPC_QP_HPIPM 0
#define NMPC_QP_PARTIAL 1
#elif DEF_NMPC_QP_PROFILE == 5
#define NMPC_QP_PLAN PARTIAL_CONDENSING_QPDUNES
#define NMPC_QP_NAME "qpdunes_partial"
#define NMPC_QP_HPIPM 0
#define NMPC_QP_PARTIAL 1
#else
#error "Unknown NMPC QP profile"
#endif

#ifndef DEF_NMPC_QP_COND_N
#define DEF_NMPC_QP_COND_N 5
#endif
#if NMPC_QP_PARTIAL && (DEF_NMPC_QP_COND_N < 1 || DEF_NMPC_QP_COND_N > DEF_NMPC_HORIZON)
#error "Condensed horizon must be between 1 and the NMPC prediction horizon"
#endif
#ifndef DEF_NMPC_QP_ITER_MAX
#if NMPC_QP_HPIPM
#define DEF_NMPC_QP_ITER_MAX 10
#elif DEF_NMPC_QP_PROFILE == 4
#define DEF_NMPC_QP_ITER_MAX 400
#else
#define DEF_NMPC_QP_ITER_MAX 100
#endif
#endif
