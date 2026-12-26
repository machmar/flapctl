/*
 * pintest — bare hardware test for the flap board.
 * Bridge starts OFF (BRAKE high, PWM 0 %). Set the pins from the PC with ../pc/pins.py,
 * which writes PORTB.OUT and TCA0.CMP1 through the Atmel-ICE. This loop only reads the ADC.
 *   PB1 = PWM (LMD 5, TCA0 WO1, 20 kHz, CMP1 0..1000 = 0..100 %), PB2 = DIR (LMD 3), PB3 = BRAKE (LMD 4)
 *   PA3 = position (AIN3), PA5 = current sense (AIN5)
 */
#include <avr/io.h>

volatile uint16_t pos, cur;     /* raw ADC counts, read by pins.py */

static uint16_t adc(uint8_t ch)
{
    ADC0.MUXPOS = ch;
    ADC0.COMMAND = ADC_STCONV_bm;
    while (ADC0.COMMAND & ADC_STCONV_bm) ;
    return ADC0.RES;
}

int main(void)
{
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);             /* 20 MHz */
    PORTB.OUT = PIN3_bm;                                /* BRAKE high, PWM low: bridge off */
    PORTB.DIR = PIN1_bm | PIN2_bm | PIN3_bm;
    TCA0.SINGLE.PER = 999;                              /* 20 MHz / 1000 = 20 kHz */
    TCA0.SINGLE.CMP1 = 0;                               /* duty 0 */
    TCA0.SINGLE.CTRLB = TCA_SINGLE_CMP1EN_bm | TCA_SINGLE_WGMODE_SINGLESLOPE_gc;
    TCA0.SINGLE.CTRLA = TCA_SINGLE_ENABLE_bm;
    ADC0.CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_VDDREF_gc | ADC_PRESC_DIV16_gc;
    ADC0.CTRLA = ADC_ENABLE_bm;

    for (;;) {
        pos = adc(ADC_MUXPOS_AIN3_gc);
        cur = adc(ADC_MUXPOS_AIN5_gc);
    }
}
