/*
 * TSAS pot link - EK-RA4E2 input node for the TSAS live attitude demo.
 *
 * The board only measures and reports; all maths happens in MATLAB (run_tsas_live.m).
 *
 *   A0 (P000, AN000)  pot 1 -> ANG, 0..100 %   (MATLAB: heading  = 3.6 * ANG deg)
 *   A1 (P001, AN001)  pot 2 -> DST, 0..100 %   (MATLAB: distance = 1.8 * DST deg)
 *   SW1 (P005)        user switch, low when pressed -> BTN = number of presses since reset
 *
 * Every 50 ms (20 lines/s) one ASCII line is sent on SCI0 TXD0 (P411), 115200 8N1:
 *
 *   ANG=37.5,DST=52.0,BTN=3\r\n
 *
 * SCI0 is the UART that the on-board J-Link passes to the debug USB (J10) as a virtual
 * COM port. BTN is a counter, not an event, so a lost line can never lose a press.
 *
 * LED1 (P207) toggles with every line sent, LED2 (P104) is on while SW1 is held.
 *
 * Polled drivers (no interrupts, no extra FSP modules): ADC0 and SCI0 are set up directly
 * on their registers; the pin functions (analog A0/A1, SCI0 on P410/P411, SW1 input,
 * LEDs) come from the board's default pin configuration applied in hal_warmstart.c.
 */
#include <stdio.h>
#include "hal_data.h"

#define UART_BAUD          115200u
#define TICK_MS            10u     /* loop period: ADC sample + switch sample */
#define TICKS_PER_LINE     5u      /* 5 x 10 ms = 50 ms per line, ADC averaged over 5 samples */
#define DEBOUNCE_TICKS     2u      /* switch level must be stable for 2 more ticks (20 ms) */

#define PIN_SW1            BSP_IO_PORT_00_PIN_05
#define PIN_LED1           BSP_IO_PORT_02_PIN_07
#define PIN_LED2           BSP_IO_PORT_01_PIN_04

static void uart_init (void)
{
    R_BSP_MODULE_START(FSP_IP_SCI, 0);
    R_SCI0->SCR = 0U;                       /* transmitter and receiver off while configuring */
    R_SCI0->SMR = 0U;                       /* asynchronous, 8 data bits, no parity, 1 stop, PCLKA/1 */
    R_SCI0->SEMR_b.BGDM = 1U;               /* 8 base clocks per bit (BGDM = ABCS = 1):  */
    R_SCI0->SEMR_b.ABCS = 1U;               /*   BRR = PCLKA / (8 * baud) - 1             */
    uint32_t pclka = R_FSP_SystemClockHzGet(FSP_PRIV_CLOCK_PCLKA);
    R_SCI0->BRR = (uint8_t) (((pclka + 4U * UART_BAUD) / (8U * UART_BAUD)) - 1U);   /* rounded */
    R_BSP_SoftwareDelay(1U, BSP_DELAY_UNITS_MILLISECONDS);   /* wait >= 1 bit period */
    R_SCI0->SCR_b.TE = 1U;                  /* enable transmitter */
}

static void uart_write (const char * s)
{
    while ('\0' != *s)
    {
        while (0U == R_SCI0->SSR_b.TDRE)
        {
            /* wait until the transmit data register is free */
        }
        R_SCI0->TDR = (uint8_t) *s++;
    }
}

static void adc_init (void)
{
    R_BSP_MODULE_START(FSP_IP_ADC, 0);
    R_ADC0->ADCSR     = 0U;                     /* single scan, software trigger */
    R_ADC0->ADCER     = 0U;                     /* 12-bit, right-aligned */
    R_ADC0->ADANSA[0] = (1U << 0) | (1U << 1);  /* AN000 (A0) and AN001 (A1) */
}

static void adc_read (uint32_t * a0, uint32_t * a1)
{
    R_ADC0->ADCSR_b.ADST = 1U;                  /* start one scan */
    while (1U == R_ADC0->ADCSR_b.ADST)
    {
        /* scan in progress */
    }
    *a0 = R_ADC0->ADDR[0];
    *a1 = R_ADC0->ADDR[1];
}

/* Average of n 12-bit samples as tenths of a percent, 0..1000 */
static uint32_t to_permille (uint32_t sum, uint32_t n)
{
    return (sum * 1000U + (n * 4095U) / 2U) / (n * 4095U);
}

void hal_entry (void)
{
    /* SW1: input with internal pull-up (pressed = low) */
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_SW1, (uint32_t) IOPORT_CFG_PORT_DIRECTION_INPUT |
                    (uint32_t) IOPORT_CFG_PULLUP_ENABLE);
    uart_init();
    adc_init();

    uint32_t       sum0 = 0U, sum1 = 0U, n = 0U, tick = 0U;
    uint32_t       presses = 0U;
    uint32_t       stable_ticks = 0U;
    bsp_io_level_t raw_prev = BSP_IO_LEVEL_HIGH;
    bsp_io_level_t sw_state = BSP_IO_LEVEL_HIGH;    /* debounced level, high = released */
    bsp_io_level_t led1 = BSP_IO_LEVEL_LOW;
    char           line[48];

    while (1)
    {
        /* pots: one scan per tick, averaged over the line period */
        uint32_t a0;
        uint32_t a1;
        adc_read(&a0, &a1);
        sum0 += a0;
        sum1 += a1;
        n++;

        /* switch: count a press on the debounced high -> low edge */
        bsp_io_level_t raw;
        R_IOPORT_PinRead(&g_ioport_ctrl, PIN_SW1, &raw);
        if (raw == raw_prev)
        {
            if (stable_ticks < DEBOUNCE_TICKS)
            {
                stable_ticks++;
            }
        }
        else
        {
            stable_ticks = 0U;
            raw_prev     = raw;
        }
        if ((stable_ticks >= DEBOUNCE_TICKS) && (raw != sw_state))
        {
            sw_state = raw;
            if (BSP_IO_LEVEL_LOW == sw_state)
            {
                presses = (presses + 1U) & 0xFFFFU;
            }
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LED2,
                              (BSP_IO_LEVEL_LOW == sw_state) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
        }

        /* every 50 ms: send one line */
        if (++tick >= TICKS_PER_LINE)
        {
            uint32_t ang = to_permille(sum0, n);
            uint32_t dst = to_permille(sum1, n);
            snprintf(line, sizeof(line), "ANG=%lu.%lu,DST=%lu.%lu,BTN=%lu\r\n",
                     (unsigned long) (ang / 10U), (unsigned long) (ang % 10U),
                     (unsigned long) (dst / 10U), (unsigned long) (dst % 10U),
                     (unsigned long) presses);
            uart_write(line);

            led1 = (BSP_IO_LEVEL_LOW == led1) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW;
            R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LED1, led1);

            sum0 = 0U;
            sum1 = 0U;
            n    = 0U;
            tick = 0U;
        }

        R_BSP_SoftwareDelay(TICK_MS, BSP_DELAY_UNITS_MILLISECONDS);
    }
}
