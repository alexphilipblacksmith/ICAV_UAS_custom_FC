#include "timing.h"

static uint32_t cyclesPerMicro = 168;


void timingInit(void){
    cyclesPerMicro = SystemCoreClock / 1000000u;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}


uint32_t micros(void){
    return DWT->CYCCNT / cyclesPerMicro;
}


void watchdogStart(uint16_t timeoutMs){

    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;   // don't reset while paused in the debugger

    // LSI is ~32 kHz, /32 gives ~1 ms per count. Longer timeouts use a bigger divider.
    // Can be called again while running to change the timeout (it can never be stopped).
    uint32_t pr = 3, counts = timeoutMs;
    while(counts > 4095u && pr < 6u){ pr++; counts /= 2u; }
    if(counts > 4095u) counts = 4095u;
    IWDG->KR = 0xCCCC;          // start (no effect if already running)
    IWDG->KR = 0x5555;          // unlock PR and RLR
    IWDG->PR = pr;              // /32, /64, /128, /256
    IWDG->RLR = counts;
    while(IWDG->SR != 0){}      // wait for the settings to land
    IWDG->KR = 0xAAAA;          // reload
}


void watchdogKick(void){
    IWDG->KR = 0xAAAA;
}
