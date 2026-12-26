/*
 * flapctl — ATtiny814 position controller for a VW 5Q0 253 691 exhaust flap
 * driven through an LMD18200T H-bridge. I2C client, see README.md (repo root) for the map.
 *
 * Pins (hardware/flapctl.kicad_sch): PB1 PWM (TCA0 WO1) -> LMD 5, PB2 DIR -> LMD 3,
 *        PB3 BRAKE -> LMD 4, PA1 SDA / PA2 SCL (TWI alternate pins),
 *        PA3 (AIN3) <- flap pos, PA5 (AIN5) <- LMD 8 current sense (2.7k to GND),
 *        PA0 UPDI. PB0, PA4, PA6, PA7 unused.
 *
 * Everything runs in interrupts: the 1 kHz control step in the TCB0 interrupt (it
 * also feeds the watchdog), the ADC at high priority so it can preempt the control
 * step, and the I2C client. main() only sleeps.
 *
 * Fail-safe: any reset (watchdog, brown-out) recalibrates and goes to START_POS.
 * A sensor fault drives the flap closed open-loop; a failed calibration is retried.
 *
 * Timing: 20 kHz PWM. Every PWM period the ADC is started by the event system
 * at mid on-time (TCA0 CMP0 = duty/2), alternating position / current, so the
 * current reading is the motor current, not current x duty. 10 pairs = 1 ms
 * control tick.
 */

/* ===== settings ===== */
#define I2C_ADDR     0x28         /* 7-bit I2C address */
#define MAX_PWM      50           /* % duty cap; more resets the board on motor start-up */
#define START_POS    100          /* % closed to go to after power-up calibration: 100 = closed, 0 = open */
/* ==================== */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <util/atomic.h>
#include <string.h>
#include <stdlib.h>

#define PWM_TOP      999          /* 20 MHz / 1000 = 20 kHz */
#define DUTY_MIN     20           /* LMD18200 needs >= 1 us input pulses */
#define SAMPLES      10           /* ps/cs are kept as 10x the averaged ADC counts */
#define STOP_MARGIN  10           /* permille kept off both end stops: never push a stall */
#define CAL_DUTY     400
#define CAL_MS       700          /* per end: 400 ms sometimes stopped short of the open stop */
#define SLEW         25           /* max duty rise per 1 ms tick: caps motor inrush (supply sag) */
#define CAL_MIN_SPAN 100          /* ADC counts the flap must move to pass cal */
#define RAW_CLOSED_NOM 127        /* measured on the bench: closed ~127, open ~879 counts */
#define HOLD_IN      30           /* 0.1 permille: settle inside 0.3 % ...            */
#define HOLD_OUT     100          /* ... and stay in zero-current hold until off by 1 % */
#define HOLD_DB      40           /* 0.1 permille of drift the hold ignores */
#define HOLD_GAIN    1            /* hold integrator gain on drift, duty x160 per 0.1 permille per ms */
#define RAW_MIN      40           /* sensor ADC counts outside 40..980 = fault (travel is ~120..900) */
#define RAW_MAX      980
#define FAILSAFE_DUTY 250         /* closing duty with a sensor fault: open-loop into the closed stop */
#define CAL_RETRY_MS 3000         /* wait before retrying a failed calibration */
#define VEL_STILL    16           /* velf units (0.1 permille/ms x16): "not moving"    */

#define PWM_bm   PIN1_bm   /* all on PORTB */
#define DIR_bm   PIN2_bm
#define BRAKE_bm PIN3_bm

enum { ST_CAL_OK = 1, ST_CAL_FAIL = 2, ST_AT_TARGET = 4, ST_ILIM = 8,
       ST_HOLD = 16, ST_CALIBRATING = 32, ST_SENSOR_FAULT = 64 };

typedef struct {            /* I2C register file, little-endian */
    uint8_t  status;        /* 0x00 R  */
    uint8_t  cmd;           /* 0x01 RW 1 = recalibrate, 2 = take target_req (debugger path) */
    uint16_t target;        /* 0x02 RW permille closed: 0 = open, 1000 = closed */
    int16_t  position;      /* 0x04 R  permille closed */
    uint16_t current;       /* 0x06 R  mA */
    int16_t  duty;          /* 0x08 R  -1000..1000, + = closing */
    uint16_t raw;           /* 0x0A R  ADC counts from the flap sensor */
    uint16_t raw_open;      /* 0x0C R  */
    uint16_t raw_closed;    /* 0x0E R  */
    uint16_t kp;            /* 0x10 RW duty per permille error, x16 */
    uint16_t ki;            /* 0x12 RW */
    uint16_t kd;            /* 0x14 RW */
    uint16_t ilim;          /* 0x16 RW mA */
    uint16_t cur_raw;       /* 0x18 R  current sense ADC counts */
    uint16_t target_req;    /* 0x1A    written by the debugger app, applied by cmd 2 */
    uint8_t  rstfr;         /* 0x1C R  reset cause of this boot (RSTCTRL.RSTFR) */
    uint8_t  boots;         /* 0x1D R  resets since power-on */
    uint16_t ticks;         /* 0x1E R  control ticks (should count 1000/s) */
    uint8_t  adcn;          /* 0x20 R  ADC conversions in the last tick (should be ~20) */
    uint16_t dmax;          /* 0x21    max PWM duty 0..1000 (debugger only: pmask covers bytes < 32) */
} regs_t;

static uint8_t boots __attribute__((section(".noinit")));   /* survives resets, not power-on */
volatile regs_t R = { .target = START_POS * 10, .kp = 160, .ki = 16, .kd = 800, .ilim = 2500, .dmax = MAX_PWM * 10 };

/* ---------------- I2C client ---------------- */
static uint8_t shadow[sizeof(regs_t)], pend[sizeof(regs_t)];
static uint8_t ptr, first, rd_started;
static uint32_t pmask;

static uint8_t writable(uint8_t a) { return (a >= 1 && a <= 3) || (a >= 0x10 && a < 0x18); }

ISR(TWI0_TWIS_vect)
{
    uint8_t s = TWI0.SSTATUS;

    if (s & (TWI_COLL_bm | TWI_BUSERR_bm)) {
        pmask = 0;
        TWI0.SCTRLB = TWI_SCMD_COMPTRANS_gc;
    } else if (s & TWI_APIF_bm) {
        if (s & TWI_AP_bm) {                       /* address match */
            if (s & TWI_DIR_bm) {                  /* host reads: consistent snapshot */
                memcpy(shadow, (const void *)&R, sizeof R);
                rd_started = 0;
            } else {
                first = 1;
            }
            TWI0.SCTRLB = TWI_ACKACT_ACK_gc | TWI_SCMD_RESPONSE_gc;
        } else {                                   /* stop: apply writes together */
            for (uint8_t i = 0; i < 0x18; i++)          /* writable() bytes all < 0x18: keeps 1UL << i in range */
                if (pmask & (1UL << i)) ((uint8_t *)&R)[i] = pend[i];
            pmask = 0;
            TWI0.SCTRLB = TWI_SCMD_COMPTRANS_gc;
        }
    } else if (s & TWI_DIF_bm) {
        if (s & TWI_DIR_bm) {                      /* host reads */
            if (rd_started && (s & TWI_RXACK_bm)) {   /* host NACKed: done */
                TWI0.SCTRLB = TWI_SCMD_COMPTRANS_gc;
                return;
            }
            TWI0.SDATA = ptr < sizeof R ? shadow[ptr] : 0xFF;
            ptr++;
            rd_started = 1;
            TWI0.SCTRLB = TWI_SCMD_RESPONSE_gc;
        } else {                                   /* host writes */
            uint8_t d = TWI0.SDATA;
            if (first) {
                ptr = d;
                first = 0;
            } else {
                if (ptr < sizeof R && writable(ptr)) { pend[ptr] = d; pmask |= 1UL << ptr; }
                ptr++;
            }
            TWI0.SCTRLB = TWI_ACKACT_ACK_gc | TWI_SCMD_RESPONSE_gc;
        }
    }
}

/* ---------------- ADC: synced to PWM ---------------- */
static volatile uint16_t pos_acc, cur_acc;
static volatile uint8_t pos_n, cur_n;

ISR(ADC0_RESRDY_vect)           /* alternates position / current, one conversion per PWM period */
{
    uint16_t v = ADC0.RES;
    if (ADC0.MUXPOS == ADC_MUXPOS_AIN3_gc) {
        pos_acc += v; pos_n++;
        ADC0.MUXPOS = ADC_MUXPOS_AIN5_gc;
    } else {
        cur_acc += v; cur_n++;
        ADC0.MUXPOS = ADC_MUXPOS_AIN3_gc;
    }
}

/* ---------------- motor ---------------- */
static int8_t pol = 1;          /* which DIR level closes the flap, found by calibration */
static int16_t dlim = 1000;     /* duty ceiling from the current limiter */
static int16_t dmax = MAX_PWM * 10;   /* user duty ceiling, from R.dmax */
static int16_t duty;            /* last applied duty, published as R.duty */

static void coast(void)         /* BRAKE high + PWM low = all outputs off, spring is free */
{
    TCA0.SINGLE.CTRLB &= ~TCA_SINGLE_CMP1EN_bm;
    PORTB.OUTSET = BRAKE_bm;
    duty = 0;
}

static void drive(int16_t u)    /* + = closing. 0 = motor shorted (damped hold) */
{
#ifdef NO_MOTOR                 /* bench build: bridge stays off */
    (void)u; coast(); return;
#endif
    int16_t lim = dlim < dmax ? dlim : dmax;
    if (u > lim) u = lim;
    if (u < -lim) u = -lim;
    if (u > -DUTY_MIN && u < DUTY_MIN) u = 0;
    int16_t base = ((u > 0) == (duty > 0)) ? abs(duty) : 0;   /* reversing restarts the ramp from 0 */
    if (abs(u) > base + SLEW) u = u > 0 ? base + SLEW : -(base + SLEW);

    uint16_t m = abs(u);
    if ((u > 0) == (pol > 0)) PORTB.OUTSET = DIR_bm; else PORTB.OUTCLR = DIR_bm;
    PORTB.OUTCLR = BRAKE_bm;
    TCA0.SINGLE.CMP1BUF = m;
    TCA0.SINGLE.CMP0BUF = m / 2 + 1;            /* ADC trigger at mid on-time; never 0 */
    if (m) TCA0.SINGLE.CTRLB |= TCA_SINGLE_CMP1EN_bm;
    else   TCA0.SINGLE.CTRLB &= ~TCA_SINGLE_CMP1EN_bm;
    duty = u;
}

/* ---------------- setup ---------------- */
static void init(void)
{
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);    /* 20 MHz, no prescaler */
    _PROTECTED_WRITE(WDT.CTRLA, WDT_PERIOD_128CLK_gc);   /* 128 ms */
    _PROTECTED_WRITE(WDT.STATUS, WDT_LOCK_bm);          /* runaway code can't turn it off */

    PORTB.OUTSET = BRAKE_bm;                    /* start coasting */
    PORTB.DIRSET = PWM_bm | DIR_bm | BRAKE_bm;
    PORTMUX.CTRLB = PORTMUX_TWI0_bm;            /* I2C on PA1/PA2 */
    PORTA.PIN1CTRL = PORT_PULLUPEN_bm;          /* SDA/SCL must not float: motor noise on open lines */
    PORTA.PIN2CTRL = PORT_PULLUPEN_bm;          /* floods the TWI interrupt and starves the loop */
    PORTA.PIN3CTRL = PORT_ISC_INPUT_DISABLE_gc | PORT_PULLUPEN_bm; /* flap position; wire off reads 1023 = fault */
    PORTA.PIN4CTRL = PORT_PULLUPEN_bm;          /* unused */
    PORTA.PIN5CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTA.PIN6CTRL = PORT_PULLUPEN_bm;          /* unused */
    PORTA.PIN7CTRL = PORT_PULLUPEN_bm;
    PORTB.PIN0CTRL = PORT_PULLUPEN_bm;

    TCA0.SINGLE.PER = PWM_TOP;
    TCA0.SINGLE.CMP0 = 1;                       /* ADC trigger must fire even at 0 duty */
    TCA0.SINGLE.CTRLB = TCA_SINGLE_WGMODE_SINGLESLOPE_gc;
    TCA0.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV1_gc | TCA_SINGLE_ENABLE_bm;

    TCB0.CCMP = F_CPU / 1000 - 1;               /* periodic interrupt mode, 1 kHz */
    TCB0.INTCTRL = TCB_CAPT_bm;
    TCB0.CTRLA = TCB_ENABLE_bm;

    EVSYS.SYNCCH0 = EVSYS_SYNCCH0_TCA0_CMP0_gc;
    EVSYS.ASYNCUSER1 = EVSYS_ASYNCUSER1_SYNCCH0_gc;    /* -> ADC0 start */

    ADC0.CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_VDDREF_gc | ADC_PRESC_DIV16_gc;  /* 1.25 MHz */
    ADC0.CTRLD = ADC_INITDLY_DLY16_gc;
    ADC0.MUXPOS = ADC_MUXPOS_AIN3_gc;
    ADC0.EVCTRL = ADC_STARTEI_bm;
    ADC0.INTCTRL = ADC_RESRDY_bm;
    ADC0.CTRLA = ADC_ENABLE_bm;

    TWI0.SADDR = I2C_ADDR << 1;
    TWI0.SCTRLA = TWI_DIEN_bm | TWI_APIEN_bm | TWI_PIEN_bm | TWI_ENABLE_bm;
}

/* ---------------- control, 1 kHz ---------------- */
enum { RUN, CAL_A, CAL_B, CAL_RELEASE, CAL_WAIT };

static void control(void)
{
    static uint8_t mode = CAL_A, status = ST_CALIBRATING, holding;
    static uint8_t out_n;                       /* ms the error has been past HOLD_OUT */
    static uint8_t bad_n, good_n;               /* ms of sensor out of / in range */
    static int16_t e_hold;                      /* error when hold began */
    static uint16_t t, raw_open, raw_closed = 1023, ra;
    static int16_t prev;
    static int32_t velf;                        /* 0.1 permille/ms, x16 */
    static int32_t iacc;                        /* integral term, in duty x160 */
    static uint16_t ps, cs;                     /* 10x averaged ADC counts */

    uint16_t pa, ca, target, kp, ki, kd, ilim;
    uint8_t pn, cn;
    uint8_t cmd;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {         /* the ADC interrupt can preempt us */
        pn = pos_n; cn = cur_n; pa = pos_acc; ca = cur_acc;
        pos_n = cur_n = 0; pos_acc = cur_acc = 0;
        cmd = R.cmd; R.cmd = 0;
        if (cmd == 2) R.target = R.target_req;
        target = R.target;
        kp = R.kp; ki = R.ki; kd = R.kd; ilim = R.ilim;
        dmax = R.dmax > 1000 ? 1000 : R.dmax;
    }
    if (cmd == 1) { mode = CAL_A; t = 0; status = (status & ST_SENSOR_FAULT) | ST_CALIBRATING; }

    if (pn) ps = (uint32_t)pa * SAMPLES / pn;   /* keep last value if the ADC missed a tick */
    if (cn) cs = (uint32_t)ca * SAMPLES / cn;
    uint16_t raw = ps / SAMPLES;
    uint16_t ma = (uint32_t)cs * 4917 / 10240;  /* 5 V/1023 per count, 377 uA/A x 2.7k */

    /* sensor fault: 20 ms out of range to set, 100 ms back in range to clear */
    if (raw < RAW_MIN || raw > RAW_MAX) {
        good_n = 0;
        if (bad_n < 20) bad_n++; else status |= ST_SENSOR_FAULT;
    } else {
        bad_n = 0;
        if (good_n < 100) good_n++; else status &= ~ST_SENSOR_FAULT;
    }

    /* current limiter: pull the duty ceiling down while over the limit */
    if (ma > ilim) {
        dlim -= (ma - ilim) / 4 + 1;
        if (dlim < 100) dlim = 100;
        status |= ST_ILIM;
    } else {
        if (dlim < 1000) dlim += 4;
        status &= ~ST_ILIM;
    }

    /* position in 0.1 permille of travel, 0 = open */
    int16_t span = (int16_t)raw_closed - (int16_t)raw_open;
    int32_t p32 = span ? (int32_t)((int16_t)ps - SAMPLES * (int16_t)raw_open) * 1000 / span : 0;
    int16_t pos = p32 > 30000 ? 30000 : p32 < -30000 ? -30000 : p32;

    t++;
    if ((mode == CAL_A || mode == CAL_B) && (status & ST_SENSOR_FAULT)) {   /* no sensor, no calibration */
        status = (status & ~(ST_CAL_OK | ST_CALIBRATING)) | ST_CAL_FAIL;
        mode = CAL_WAIT; t = 0;
    }
    switch (mode) {
    case CAL_A:                                 /* run into one end stop ... */
        pol = 1;
        drive(CAL_DUTY);
        if (t >= CAL_MS) { ra = raw; mode = CAL_B; t = 0; }
        break;
    case CAL_B:                                 /* ... then the other */
        drive(-CAL_DUTY);
        if (t < CAL_MS) break;
        if (abs((int16_t)raw - (int16_t)ra) < CAL_MIN_SPAN) {
            status = (status & ~(ST_CAL_OK | ST_CALIBRATING)) | ST_CAL_FAIL;
            mode = CAL_WAIT; t = 0;
        } else {                                /* closed = the end nearer the bench value */
            uint8_t a_closed = abs((int16_t)ra - RAW_CLOSED_NOM) < abs((int16_t)raw - RAW_CLOSED_NOM);
            raw_closed = a_closed ? ra : raw;
            raw_open = a_closed ? raw : ra;
            pol = a_closed ? 1 : -1;
            status = (status & ~ST_CAL_FAIL) | ST_CAL_OK;
            mode = CAL_RELEASE; t = 0;
        }
        break;
    case CAL_WAIT:                              /* failed: motor off, then try again, forever */
        coast();
        if (t >= CAL_RETRY_MS) { mode = CAL_A; t = 0; status |= ST_CALIBRATING; }
        break;
    case CAL_RELEASE:
        coast();
        if (t >= 100) { mode = RUN; status &= ~ST_CALIBRATING; prev = pos; velf = 0; iacc = 0; holding = 0; }
        break;
    default: {
        if (!(status & ST_CAL_OK)) { coast(); break; }
        if (status & ST_SENSOR_FAULT) {         /* blind: push closed, restart the loop cleanly after */
            drive(FAILSAFE_DUTY);
            prev = pos; velf = 0; iacc = 0; holding = 0;
            status &= ~(ST_AT_TARGET | ST_HOLD);
            break;
        }
        int16_t tgt = target < STOP_MARGIN ? STOP_MARGIN
                    : target > 1000 - STOP_MARGIN ? 1000 - STOP_MARGIN : target;
        int16_t e = tgt * 10 - pos;
        velf += ((((int32_t)pos - prev) << 4) - velf) / 4;
        prev = pos;

        /* at target and still: hold with the integrator's learned spring force, P and D off.
           Shorting the motor (duty 0) let the spring drag it out of the band -> kick -> overshoot limit cycle. */
        if (holding) { out_n = abs(e) > HOLD_OUT ? out_n + 1 : 0; if (out_n > 20) holding = 0; }   /* 20 ms: sensor spikes don't count */
        else if (abs(e) < HOLD_IN && labs(velf) < VEL_STILL) { holding = 1; e_hold = e; out_n = 0; }

        if (!holding) {
            if (abs(e) < 1000) iacc += (int32_t)ki * e / 16;   /* integrate only within 10 % */
        } else {                                /* hold: I on drift since entry, with a leak, so    */
            int16_t d = e - e_hold;             /* the duty sinks to what the spring needs and */
            d = d > HOLD_DB ? d - HOLD_DB : d < -HOLD_DB ? d + HOLD_DB : 0;   /* creep/noise below 0.4 % ignored */
            if (!out_n) iacc += (int32_t)d * HOLD_GAIN;   /* frozen while leaving: no wind-up on a new target */
            iacc -= iacc > 0 ? 4 + iacc / 1024  /* to 0 where friction holds (brake, ~0 current),   */
                  : iacc < 0 ? -4 + iacc / 1024 : 0;     /* without the kick of dropping it at once */
        }
        if (iacc > 160000) iacc = 160000;
        if (iacc < -160000) iacc = -160000;

        if (holding) {
            drive(iacc / 160);
        } else {
            int32_t u = ((int32_t)kp * e + iacc - (int32_t)kd * velf / 16) / 160;
            if (u > 1000) u = 1000;
            if (u < -1000) u = -1000;
            drive(u);
        }
        if (holding || abs(e) < 20) status |= ST_AT_TARGET; else status &= ~ST_AT_TARGET;
        if (holding) status |= ST_HOLD; else status &= ~ST_HOLD;
    }
    }

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        R.status = status; R.position = pos / 10; R.current = ma; R.raw = raw; R.duty = duty;
        R.raw_open = raw_open; R.raw_closed = raw_closed; R.cur_raw = cs / SAMPLES; R.ticks++; R.adcn = pn + cn;
    }
}

ISR(TCB0_INT_vect)                              /* 1 kHz */
{
    TCB0.INTFLAGS = TCB_CAPT_bm;
    control();
    __asm__ __volatile__("wdr");                /* only a completed control step feeds the watchdog */
}

int main(void)
{
    uint8_t why = RSTCTRL.RSTFR;
    RSTCTRL.RSTFR = why;                        /* write-1-to-clear */
    if (why & RSTCTRL_PORF_bm) boots = 0;
    R.rstfr = why; R.boots = ++boots;
    init();
    CPUINT.LVL1VEC = ADC0_RESRDY_vect_num;      /* ADC preempts the control step: no lost samples */
    sei();
    set_sleep_mode(SLEEP_MODE_IDLE);            /* timers, ADC and TWI keep running */
    sleep_enable();
    for (;;) sleep_cpu();
}
