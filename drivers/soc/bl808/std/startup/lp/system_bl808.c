#include "bl808.h"
#include "bflb_core.h"
#include "glb_reg.h"

void SystemInit(void)
{
    uint32_t i = 0;

    /* get interrupt level from info */
    CLIC->CLICCFG = (((CLIC->CLICINFO & CLIC_INFO_CLICINTCTLBITS_Msk) >> CLIC_INFO_CLICINTCTLBITS_Pos) << CLIC_CLICCFG_NLBIT_Pos);

    /* Start with both per-source gates masked before configuring shared CLIC slots. */
    putreg32(0, GLB_BASE + GLB_CORE_CFG22_OFFSET);
    putreg32(0, GLB_BASE + GLB_CORE_CFG23_OFFSET);

    /* RM v1.3 section 1.2.3: 32 external inputs, plus core-local slots. */
    for (i = 0; i < CPU_LP_MAX_IRQ_NUM; i++) {
        CLIC->CLICINT[i].IE = 0;
        CLIC->CLICINT[i].IP = 0;
        CLIC->CLICINT[i].ATTR = 1; /* use vector interrupt */
    }

    CLIC->CLICINT[MSOFT_IRQn].ATTR = 0x3;
}

void System_Post_Init(void)
{
    /* global IRQ enable */
    __enable_irq();
}
