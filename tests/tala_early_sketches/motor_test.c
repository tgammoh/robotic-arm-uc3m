/*
 * motor_test.c
 * DC motor test for the robotic arm: ATmega2560 (Arduino Mega 2560) + 2x TB6612FNG
 * Motors: 3x 25GA-370, 12 V, 30 RPM
 *
 * Toolchain: Microchip Studio, "GCC C Executable Project", device ATmega2560.
 * Clock: 16 MHz crystal on the Arduino Mega board (no fuse changes needed).
 *
 * What it does, forever, for each motor channel in turn (NUM_CHANNELS, default 1 = J1 only):
 *   - blinks the on-board LED (D13) 1, 2 or 3 times = channel number
 *   - forward: ramps 0 -> MAX_DUTY_PCT, holds 2 s
 *   - short brake 0.5 s, coast 0.5 s
 *   - reverse: ramps 0 -> MAX_DUTY_PCT, holds 2 s
 *   - coast 1 s, then waits 2 s before the next channel
 * Messages are also sent on the USB serial port at 9600 baud.
 *
 * PIN MAP (Arduino name / AVR port)
 *   Driver 1  PWMA <- D6  / PH3 (OC4A)   AIN1 <- D22 / PA0   AIN2 <- D23 / PA1   -> motor J1 (base)
 *   Driver 1  PWMB <- D7  / PH4 (OC4B)   BIN1 <- D24 / PA2   BIN2 <- D25 / PA3   -> motor J2 (shoulder)
 *   Driver 2  PWMA <- D8  / PH5 (OC4C)   AIN1 <- D26 / PA4   AIN2 <- D27 / PA5   -> motor J3 (elbow)
 *   Both drivers STBY <- D28 / PA6
 *   Status LED: D13 / PB7
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>

/* ---------------- Settings you may change ---------------- */
#define MAX_DUTY_PCT   60U     /* max speed during the test, % (start low, raise later) */
#define RAMP_STEPS     50U     /* steps in each ramp */
#define RAMP_STEP_MS   40U     /* ms per step -> 50 x 40 ms = 2 s ramp */
#define HOLD_MS        2000U   /* time at max speed in each direction */
#define NUM_CHANNELS   1U      /* 1 = test only J1 (Driver 1 A); 3 = all three motors */

/* PWM: Timer4, Fast PWM mode 14 (TOP = ICR4), prescaler 1
 * f_pwm = 16 MHz / (1 * (PWM_TOP + 1)) = 20 kHz (silent, TB6612FNG allows up to 100 kHz) */
#define PWM_TOP        799U

#define STBY_PIN       PA6
#define LED_PIN        PB7

/* ---------------- Motor channel table ---------------- */
typedef struct {
    volatile uint16_t *ocr;   /* PWM compare register */
    uint8_t in1;              /* direction pin 1 on PORTA */
    uint8_t in2;              /* direction pin 2 on PORTA */
    const char *name;
} motor_t;

static const motor_t motors[3] = {
    { &OCR4A, PA0, PA1, "Channel 1: Driver 1 A (J1 base)"     },
    { &OCR4B, PA2, PA3, "Channel 2: Driver 1 B (J2 shoulder)" },
    { &OCR4C, PA4, PA5, "Channel 3: Driver 2 A (J3 elbow)"    },
};

/* ---------------- Small helpers ---------------- */
static void wait_ms(uint16_t ms)
{
    while (ms--) {
        _delay_ms(1);
    }
}

static void uart_init(void)
{
    /* 9600 baud at 16 MHz, normal speed: UBRR = 16e6 / (16 * 9600) - 1 = 103 */
    UBRR0H = 0;
    UBRR0L = 103;
    UCSR0A = 0;
    UCSR0B = (1 << TXEN0);                    /* transmit only */
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);   /* 8 data bits, no parity, 1 stop */
}

static void uart_putc(char c)
{
    while (!(UCSR0A & (1 << UDRE0))) {
        /* wait for empty buffer */
    }
    UDR0 = (uint8_t)c;
}

static void uart_puts(const char *s)
{
    while (*s) {
        if (*s == '\n') {
            uart_putc('\r');
        }
        uart_putc(*s++);
    }
}

static void led_blink(uint8_t times)
{
    for (uint8_t i = 0; i < times; i++) {
        PORTB |= (1 << LED_PIN);
        wait_ms(200);
        PORTB &= ~(1 << LED_PIN);
        wait_ms(300);
    }
}

/* ---------------- Hardware init ---------------- */
static void io_init(void)
{
    /* Direction pins PA0..PA5 and STBY PA6 as outputs, all low (drivers in standby, motors off) */
    DDRA  |= 0x3F | (1 << STBY_PIN);
    PORTA &= (uint8_t)~(0x3F | (1 << STBY_PIN));

    /* Status LED */
    DDRB  |= (1 << LED_PIN);
    PORTB &= ~(1 << LED_PIN);
}

static void pwm_init(void)
{
    /* OC4A (PH3), OC4B (PH4), OC4C (PH5) as outputs */
    DDRH |= (1 << PH3) | (1 << PH4) | (1 << PH5);

    OCR4A = 0;
    OCR4B = 0;
    OCR4C = 0;
    ICR4  = PWM_TOP;

    /* Non-inverting on A, B, C; Fast PWM mode 14 (WGM43:0 = 1110) */
    TCCR4A = (1 << COM4A1) | (1 << COM4B1) | (1 << COM4C1) | (1 << WGM41);
    TCCR4B = (1 << WGM43) | (1 << WGM42) | (1 << CS40);   /* prescaler 1 -> starts timer */
}

/* ---------------- Motor control ---------------- */
/* speed_pct: -100..+100. Positive = forward (IN1 high), negative = reverse (IN2 high),
 * 0 = coast (IN1 = IN2 = low). Clamped to +/- MAX_DUTY_PCT. */
static void motor_set(const motor_t *m, int8_t speed_pct)
{
    uint8_t mag;
    uint8_t mask = (uint8_t)((1 << m->in1) | (1 << m->in2));

    if (speed_pct >  (int8_t)MAX_DUTY_PCT) speed_pct =  (int8_t)MAX_DUTY_PCT;
    if (speed_pct < -(int8_t)MAX_DUTY_PCT) speed_pct = -(int8_t)MAX_DUTY_PCT;

    mag = (uint8_t)((speed_pct < 0) ? -speed_pct : speed_pct);

    *m->ocr = 0;                          /* PWM off while direction changes */

    if (speed_pct > 0) {
        PORTA = (uint8_t)((PORTA & ~mask) | (1 << m->in1));
    } else if (speed_pct < 0) {
        PORTA = (uint8_t)((PORTA & ~mask) | (1 << m->in2));
    } else {
        PORTA &= (uint8_t)~mask;          /* coast */
    }

    *m->ocr = (uint16_t)(((uint32_t)mag * PWM_TOP) / 100U);
}

/* Short brake: IN1 = IN2 = high (motor terminals shorted through the driver) */
static void motor_brake(const motor_t *m)
{
    *m->ocr = 0;
    PORTA |= (uint8_t)((1 << m->in1) | (1 << m->in2));
}

static void motor_ramp(const motor_t *m, int8_t dir)
{
    for (uint16_t i = 0; i <= RAMP_STEPS; i++) {
        int8_t pct = (int8_t)((i * MAX_DUTY_PCT) / RAMP_STEPS);
        motor_set(m, (int8_t)(dir * pct));
        wait_ms(RAMP_STEP_MS);
    }
}

static void test_channel(uint8_t idx)
{
    const motor_t *m = &motors[idx];

    uart_puts("\n=== ");
    uart_puts(m->name);
    uart_puts(" ===\n");
    led_blink((uint8_t)(idx + 1));

    uart_puts("Forward ramp\n");
    motor_ramp(m, +1);
    uart_puts("Forward hold\n");
    wait_ms(HOLD_MS);

    uart_puts("Brake\n");
    motor_brake(m);
    wait_ms(500);
    motor_set(m, 0);
    wait_ms(500);

    uart_puts("Reverse ramp\n");
    motor_ramp(m, -1);
    uart_puts("Reverse hold\n");
    wait_ms(HOLD_MS);

    uart_puts("Coast (stop)\n");
    motor_set(m, 0);
    wait_ms(1000);
}

/* ---------------- Main ---------------- */
int main(void)
{
    io_init();
    pwm_init();
    uart_init();

    uart_puts("\nTB6612FNG motor test - robotic arm\n");
    uart_puts("Starting in 3 s...\n");
    wait_ms(3000);

    PORTA |= (1 << STBY_PIN);             /* enable both drivers */

    for (;;) {
        for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
            test_channel(i);
            wait_ms(2000);
        }
    }
}
