/**
 * @file interrupt.c
 * @brief
 *
 * Copyright (c) 2021 Bouffalolab team
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 */
#include "bflb_core.h"
#include "bl808.h"
#include "glb_reg.h"
#include <csi_core.h>
#include "irq_ctx.h"

typedef void (*pFunc)(void);

struct bflb_irq_info_s g_irqvector[CONFIG_IRQ_NUM];

extern void default_trap_handler(void);
extern void default_interrupt_handler(void);

const pFunc __Vectors[] __attribute__((section(".vector"), aligned(64))) = {
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*  3: M-mode Soft IRQ   */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*  7: M-mode Timer IRQ  */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */
    default_interrupt_handler, /*         */

    default_interrupt_handler, //BMX_ERR_IRQHandler_Wrapper,              /* 16 +  0 */
    default_interrupt_handler, //BMX_TO_IRQHandler_Wrapper,               /* 16 +  1 */
    default_interrupt_handler, //L1C_BMX_ERR_IRQHandler_Wrapper,          /* 16 +  2 */
    default_interrupt_handler, //L1C_BMX_TO_IRQHandler_Wrapper,           /* 16 +  3 */
    default_interrupt_handler, //SEC_BMX_ERR_IRQHandler_Wrapper,          /* 16 +  4 */
    default_interrupt_handler, //RF_TOP_INT0_IRQHandler_Wrapper,          /* 16 +  5 */
    default_interrupt_handler, //RF_TOP_INT1_IRQHandler_Wrapper,          /* 16 +  6 */
    default_interrupt_handler, //SDIO_IRQHandler_Wrapper,                 /* 16 +  7 */
    default_interrupt_handler, //DMA_BMX_ERR_IRQHandler_Wrapper,          /* 16 +  8 */
    default_interrupt_handler, //SEC_GMAC_IRQHandler_Wrapper,             /* 16 +  9 */
    default_interrupt_handler, //SEC_CDET_IRQHandler_Wrapper,             /* 16 + 10 */
    default_interrupt_handler, //SEC_PKA_IRQHandler_Wrapper,              /* 16 + 11 */
    default_interrupt_handler, //SEC_TRNG_IRQHandler_Wrapper,             /* 16 + 12 */
    default_interrupt_handler, //SEC_AES_IRQHandler_Wrapper,              /* 16 + 13 */
    default_interrupt_handler, //SEC_SHA_IRQHandler_Wrapper,              /* 16 + 14 */
    default_interrupt_handler, //DMA_ALL_IRQHandler_Wrapper,              /* 16 + 15 */
    default_interrupt_handler, //0,                                       /* 16 + 16 */
    default_interrupt_handler, //0,                                       /* 16 + 17 */
    default_interrupt_handler, //0,                                       /* 16 + 18 */
    default_interrupt_handler, //IRTX_IRQHandler_Wrapper,                 /* 16 + 19 */
    default_interrupt_handler, //IRRX_IRQHandler_Wrapper,                 /* 16 + 20 */
    default_interrupt_handler, //0,                                       /* 16 + 21 */
    default_interrupt_handler, //0,                                       /* 16 + 22 */
    default_interrupt_handler, //SF_CTRL_IRQHandler_Wrapper,              /* 16 + 23 */
    default_interrupt_handler, //0,                                       /* 16 + 24 */
    default_interrupt_handler, //GPADC_DMA_IRQHandler_Wrapper,            /* 16 + 25 */
    default_interrupt_handler, //EFUSE_IRQHandler_Wrapper,                /* 16 + 26 */
    default_interrupt_handler, //SPI_IRQHandler_Wrapper,                  /* 16 + 27 */
    default_interrupt_handler, //0,                                       /* 16 + 28 */
    default_interrupt_handler, //UART0_IRQHandler_Wrapper,                /* 16 + 29 */
    default_interrupt_handler, //UART1_IRQHandler_Wrapper,                /* 16 + 30 */
    default_interrupt_handler, //0,                                       /* 16 + 31 */
    default_interrupt_handler, //I2C_IRQHandler_Wrapper,                  /* 16 + 32 */
    default_interrupt_handler, //0,                                       /* 16 + 33 */
    default_interrupt_handler, //PWM_IRQHandler_Wrapper,                  /* 16 + 34 */
    default_interrupt_handler, //0,                                       /* 16 + 35 */
    default_interrupt_handler, //TIMER_CH0_IRQHandler_Wrapper,            /* 16 + 36 */
    default_interrupt_handler, //TIMER_CH1_IRQHandler_Wrapper,            /* 16 + 37 */
    default_interrupt_handler, //TIMER_WDT_IRQHandler_Wrapper,            /* 16 + 38 */
    default_interrupt_handler, //0,                                       /* 16 + 39 */
    default_interrupt_handler, //0,                                       /* 16 + 40 */
    default_interrupt_handler, //0,                                       /* 16 + 41 */
    default_interrupt_handler, //0,                                       /* 16 + 42 */
    default_interrupt_handler, //0,                                       /* 16 + 43 */
    default_interrupt_handler, //GPIO_INT0_IRQHandler_Wrapper,            /* 16 + 44 */
    default_interrupt_handler, //0,                                       /* 16 + 45 */
    default_interrupt_handler, //0,                                       /* 16 + 46 */
    default_interrupt_handler, //0,                                       /* 16 + 47 */
    default_interrupt_handler, //0,                                       /* 16 + 48 */
    default_interrupt_handler, //0,                                       /* 16 + 49 */
    default_interrupt_handler, //PDS_WAKEUP_IRQHandler_Wrapper,           /* 16 + 50 */
    default_interrupt_handler, //HBN_OUT0_IRQHandler_Wrapper,             /* 16 + 51 */
    default_interrupt_handler, //HBN_OUT1_IRQHandler_Wrapper,             /* 16 + 52 */
    default_interrupt_handler, //BOR_IRQHandler_Wrapper,                  /* 16 + 53 */
    default_interrupt_handler, //WIFI_IRQHandler_Wrapper,                 /* 16 + 54 */
    default_interrupt_handler, //BZ_PHY_IRQHandler_Wrapper,               /* 16 + 55 */
    default_interrupt_handler, //BLE_IRQHandler_Wrapper,                  /* 16 + 56 */
    default_interrupt_handler, //MAC_TXRX_TIMER_IRQHandler_Wrapper,       /* 16 + 57 */
    default_interrupt_handler, //MAC_TXRX_MISC_IRQHandler_Wrapper,        /* 16 + 58 */
    default_interrupt_handler, //MAC_RX_TRG_IRQHandler_Wrapper,           /* 16 + 59 */
    default_interrupt_handler, //MAC_TX_TRG_IRQHandler_Wrapper,           /* 16 + 60 */
    default_interrupt_handler, //MAC_GEN_IRQHandler_Wrapper,              /* 16 + 61 */
    default_interrupt_handler, //MAC_PORT_TRG_IRQHandler_Wrapper,         /* 16 + 62 */
    default_interrupt_handler, //WIFI_IPC_PUBLIC_IRQHandler_Wrapper,      /* 16 + 63 */
};

void exception_entry(uintptr_t *regs)
{
    unsigned long cause;
    unsigned long epc;
    unsigned long tval;

    printf("exception_entry\r\n");

    cause = READ_CSR(CSR_MCAUSE);
    printf("mcause=%08x\r\n", (int)cause);
    epc = READ_CSR(CSR_MEPC);
    printf("mepc:%08x\r\n", (int)epc);
    tval = READ_CSR(CSR_MTVAL);
    printf("mtval:%08x\r\n", (int)tval);

    cause = (cause & 0x3ff);

    const char *mcause_str[] = {
        "Instruction address misaligned",
        "Instruction access fault",
        "Illegal instruction",
        "Breakpoint",
        "Load address misaligned",
        "Load access fault",
        "Store/AMO address misaligned",
        "Store/AMO access fault",
        "Environment call from U-mode",
        "Environment call from S-mode",
        "RSVD",
        "Environment call from M-mode",
        "Instruction page fault",
        "Load page fault",
        "RSVD",
        "Store/AMO page fault"
    };

    printf("%s\r\n", mcause_str[cause & 0xf]);
// clang-format off
#ifdef CONFIG_TRAP_DUMP_ALL_REGS
    printf("ra = 0x%08x  ", regs[REG_RA]); printf("sp = 0x%08x  ", regs[REG_SP]); printf("gp = 0x%08x  ", regs[REG_GP]);
    printf("tp = 0x%08x  ", regs[REG_TP]); printf("\n\r");

    printf("t0 = 0x%08x  ", regs[REG_T0]); printf("t1 = 0x%08x  ", regs[REG_T1]); printf("t2 = 0x%08x  ", regs[REG_T2]);
    printf("\n\r");

    printf("a0 = 0x%08x  ", regs[REG_A0]); printf("a1 = 0x%08x  ", regs[REG_A1]); printf("a2 = 0x%08x  ", regs[REG_A2]);
    printf("a3 = 0x%08x  ", regs[REG_A3]); printf("\n\r");
    printf("a4 = 0x%08x  ", regs[REG_A4]); printf("a5 = 0x%08x  ", regs[REG_A5]); printf("\n\r");

    /* RV32E has only x0-x15; the trap frame saves s0/s1 and a0-a5. */
    printf("s0 = 0x%08x  ", regs[REG_S0]); printf("s1 = 0x%08x  ", regs[REG_S1]); printf("\n\r");
#endif
    // clang-format on
    if ((cause == 8) || (cause == 11)) {
        /* The assembly return restores mepc from this saved frame. ECALL is 32-bit. */
        regs[REG_EPC] = epc + 4;
    } else {
        while (1) {
        }
    }
}

extern volatile uint32_t g_bl808_lp_software_pending[2];

static void bl808_lp_dispatch_irq(uint32_t irq_num)
{
    if (irq_num < CONFIG_IRQ_NUM) {
        irq_callback handler = g_irqvector[irq_num].handler;
        void *arg = g_irqvector[irq_num].arg;

        if (handler) {
            handler(irq_num, arg);
        }
    }
}

void interrupt_entry(void)
{
    uint32_t clic_irq = READ_CSR(CSR_MCAUSE) & 0x3FF;

    if (clic_irq < IRQ_NUM_BASE) {
        /* Core-local IRQs, including software pending, do not use GLB gates. */
        bl808_lp_dispatch_irq(clic_irq);
        return;
    }
    if (clic_irq >= CPU_LP_MAX_IRQ_NUM) {
        return;
    }

    /* RM v1.3 section 1.2.3: 32 LP external inputs. SDK N/N+32 source
     * pairing is demultiplexed through the two GLB E902 status banks. */
    uintptr_t flags = bflb_irq_save();
    uint32_t source_mask = 1UL << (clic_irq - IRQ_NUM_BASE);
    uint32_t pending0 = (getreg32(GLB_BASE + GLB_CORE_CFG24_OFFSET) | g_bl808_lp_software_pending[0]) &
                        getreg32(GLB_BASE + GLB_CORE_CFG22_OFFSET) & source_mask;
    uint32_t pending1 = (getreg32(GLB_BASE + GLB_CORE_CFG25_OFFSET) | g_bl808_lp_software_pending[1]) &
                        getreg32(GLB_BASE + GLB_CORE_CFG23_OFFSET) & source_mask;

    /* Consume both snapshots before callbacks can request another interrupt.
     * Requests for disabled sources remain queued until enabled. */
    g_bl808_lp_software_pending[0] &= ~pending0;
    g_bl808_lp_software_pending[1] &= ~pending1;
    bflb_irq_restore(flags);

    if (pending0) {
        bl808_lp_dispatch_irq(clic_irq);
    }
    if (pending1) {
        bl808_lp_dispatch_irq(clic_irq + (CPU_LP_MAX_IRQ_NUM - IRQ_NUM_BASE));
    }
}
