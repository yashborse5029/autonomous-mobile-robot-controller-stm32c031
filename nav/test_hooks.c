/* test_hooks.c - compiled only when TEST_HOOKS is ON. Every symbol starts with th_. */
#include "test_hooks.h"

volatile uint32_t th_inj;
volatile uint32_t th_enc_sim = 1u;   /* Wokwi motors do not turn the encoders */
volatile uint32_t th_arm;

uint32_t th_take_arm(void)
{
    uint32_t a = th_arm;
    th_arm = 0u;
    return a;
}

int th_key(char k, osThreadId_t nav_task)
{
    static uint32_t suspended;

    switch (k) {
    case 'a': th_arm = 1u; break;
    case 'e': th_inj ^= INJ_ESTOP; break;
    case 'u': th_inj ^= INJ_ULTRA; break;
    case 'b': th_inj ^= INJ_BUMP; break;
    case 'j': th_inj ^= INJ_NOTOK; break;
    case 'z': th_inj ^= INJ_WALL; break;
    case '5': th_inj |= INJ_ESTOP | INJ_ULTRA | INJ_BUMP; break;  /* one write */
    case '0': th_inj = 0u; break;
    case 'n': th_enc_sim ^= 1u; break;
    case 'h':
        suspended ^= 1u;
        if (suspended) (void)osThreadSuspend(nav_task); else (void)osThreadResume(nav_task);
        return (int)suspended;
    default: break;
    }
    return -1;
}
