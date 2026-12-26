/* test_hooks.h - fault injection. Without TEST_HOOKS everything here is constant 0. */
#ifndef TEST_HOOKS_H
#define TEST_HOOKS_H

#include <stdint.h>
#include "cmsis_os2.h"

#define INJ_ESTOP 1u
#define INJ_ULTRA 2u
#define INJ_BUMP  4u
#define INJ_NOTOK 8u
#define INJ_WALL  16u

#ifdef TEST_HOOKS
extern volatile uint32_t th_inj, th_enc_sim, th_arm;
int th_key(char k, osThreadId_t nav_task);   /* 1 suspended, 0 resumed, -1 other */
uint32_t th_take_arm(void);
#define TH_INJ()      th_inj
#define TH_ENC_SIM()  th_enc_sim
#define TH_TAKE_ARM() th_take_arm()
#else
#define TH_INJ()      0u
#define TH_ENC_SIM()  0u
#define TH_TAKE_ARM() 0u
#endif

#endif
