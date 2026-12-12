/* Codigo 2 - Ensayo manual autonomo, revision R4 simplificada.
 * ATmega328P, 16 MHz. PWM D9/PB1, SPI TMAG5170, UART TX 9600.
 * Un ensayo por reset; no recibe comandos. Tiempo incluye la rampa.
 * Lectura XYZ secuencial, CRC y configuracion conservados de R4.
 */
#ifndef F_CPU
#define F_CPU 16000000UL
#endif
#if F_CPU != 16000000UL
#error Se requieren 16 MHz
#endif
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

/* EDITAR SOLO ESTOS PARAMETROS PARA EL ENSAYO */
#define DUTY_PERCENT 40U
#define TIEMPO_SEGUNDOS 30UL
#define EXIGIR_SENSOR 1 /* 0: prueba de PWM sin sensor, solo en banco */
#define RAMPA_INTERVALO_MS 10U
#define MUESTREO_MS 100UL
#define ENVIO_MS 200UL
#if DUTY_PERCENT > 90 || TIEMPO_SEGUNDOS < 1 || TIEMPO_SEGUNDOS > 300
#error Duty permitido 0..90; tiempo 1..300 s
#endif
#if EXIGIR_SENSOR != 0 && EXIGIR_SENSOR != 1
#error EXIGIR_SENSOR debe valer 0 o 1
#endif

static volatile uint32_t ticks, remaining;
static volatile uint8_t running, finished, watchdog_fault, sensor_ok;
static volatile uint8_t duty_actual, ramp_ticks;
static int16_t xyz[3];
static uint16_t full_scale;

void early_watchdog(void) __attribute__((naked, section(".init3")));
void early_watchdog(void) { MCUSR = 0; wdt_disable(); }

/* PWM y temporizacion: el temporizador detiene la salida aun durante SPI/UART. */
static void pwm_off(void) {
    TCCR1A = _BV(WGM11);
    PORTB &= ~_BV(PB1);
    OCR1A = 0;
    duty_actual = 0;
}
static void stop(void) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        running = 0; remaining = 0; ramp_ticks = 0; pwm_off();
    }
}
ISR(TIMER0_COMPA_vect) {
    ++ticks;
    if (!running) return;
    if (!remaining || --remaining == 0) {
        stop(); finished = 1; return;
    }
    #if DUTY_PERCENT > 0
    if (duty_actual < DUTY_PERCENT && ++ramp_ticks >= RAMPA_INTERVALO_MS) {
        ramp_ticks = 0;
        ++duty_actual;
        OCR1A = 4U * duty_actual - 1U; /* 400 cuentas por periodo */
        TCCR1A = _BV(WGM11) | _BV(COM1A1);
    }
    #endif
}
ISR(WDT_vect) {
    stop(); sensor_ok = 0; watchdog_fault = 1;
    wdt_disable(); /* no reiniciar automaticamente el ensayo */
}
static uint32_t now(void) {
    uint32_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { value = ticks; }
    return value;
}

static void uart_puts(const char *s) {
    while (*s) {
        /* El temporizador sigue activo durante transmision. */
        while (!(UCSR0A & _BV(UDRE0))) { }
        UDR0 = *s++;
    }
}

static uint8_t spi(uint8_t value) {
    SPDR = value;
    uint16_t timeout = 2000U;
    while (!(SPSR & _BV(SPIF)) && --timeout) { }
    if (!timeout) sensor_ok = 0;
    return SPDR;
}

/* CRC4 x^4+x+1, semilla F; 28 bits de datos seguidos por cuatro ceros. */
static uint8_t crc4(uint32_t frame) {
    uint8_t crc = 15;
    frame &= 0xFFFFFFF0UL;
    for (uint8_t i = 0; i < 32; ++i) {
        uint8_t feedback = ((frame >> 31) ^ (crc >> 3)) & 1U;
        crc = ((crc << 1) & 15U) ^ (feedback ? 3U : 0U);
        frame <<= 1;
    }
    return crc;
}

static bool transaction(uint8_t address, uint16_t value, uint16_t *result) {
    uint32_t tx = ((uint32_t)address << 24) | ((uint32_t)value << 8);
    tx |= crc4(tx);
    uint32_t answer = 0;
    PORTB &= ~_BV(PB2);
    _delay_us(2);
    for (uint8_t i = 0; i < 4; ++i) {
        answer = (answer << 8) | spi((uint8_t)(tx >> 24));
        tx <<= 8;
        if (!sensor_ok) break;
    }
    PORTB |= _BV(PB2);
    _delay_us(2);
    if (result) *result = (uint16_t)(answer >> 8);
    return sensor_ok && answer != 0 && answer != 0xFFFFFFFFUL &&
           crc4(answer) == (answer & 15U);
}

static bool read_reg(uint8_t reg, uint16_t *value) {
    return transaction(reg | 0x80U, 0, value);
}

static bool check_config(void) {
    uint16_t device, sensor, system, test;
    return read_reg(0, &device) && device == 0x0020 &&
           read_reg(1, &sensor) && sensor == 0x01EA &&
           read_reg(2, &system) && system == 0 &&
           read_reg(15, &test) && !(test & 4U) &&
           ((test >> 4) & 3U) == (full_scale == 300U ? 1U : 0U);
}

static bool sample(void) {
    uint16_t raw;
    int16_t pending[3];
    if (!check_config()) return false;
    /* XYZ secuencial; publicar solo si las tres lecturas son validas. */
    for (uint8_t axis = 0; axis < 3; ++axis) {
        if (!read_reg(9U + axis, &raw)) return false;
        pending[axis] = (int16_t)raw;
        if (pending[axis] >= 32400 || pending[axis] <= -32400) return false;
    }
    memcpy(xyz, pending, sizeof xyz);
    return true;
}

static void format_mt(float field, char *text, uint8_t capacity) {
    int32_t scaled = (int32_t)(fabsf(field) * 1000.0f + 0.5f);
    snprintf(text, capacity, "%s%ld.%03u",
             field < 0.0f && scaled ? "-" : "",
             (long)(scaled / 1000L), (unsigned int)(scaled % 1000L));
}

static void print_field_mt(void) {
    float scale = (float)full_scale / 32768.0f;
    float x_mT = ((int16_t)xyz[0]) * scale;
    float y_mT = ((int16_t)xyz[1]) * scale;
    float z_mT = ((int16_t)xyz[2]) * scale;
    float total_mT = sqrtf(x_mT * x_mT + y_mT * y_mT + z_mT * z_mT);
    char x[16], y[16], z[16], total[16], text[100];
    format_mt(x_mT, x, sizeof x); format_mt(y_mT, y, sizeof y);
    format_mt(z_mT, z, sizeof z); format_mt(total_mT, total, sizeof total);
    snprintf(text, sizeof text, "X_mT:%s\tY_mT:%s\tZ_mT:%s\tB_mT:%s\r\n",
             x, y, z, total);
    uart_puts(text);
}

static void init(void) {
    cli();
    PORTB &= ~_BV(PB1); DDRB |= _BV(PB1); pwm_off();
    TCCR1A = _BV(WGM11);
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
    ICR1 = 399; TCNT1 = 0; /* 16 MHz / (1 * 400) = 40 kHz */
    TCCR0A = _BV(WGM01); TCCR0B = _BV(CS01) | _BV(CS00);
    OCR0A = 249; TCNT0 = 0; TIMSK0 = _BV(OCIE0A); /* 1 ms */
    UBRR0H = 0; UBRR0L = 103; /* 9600 8N1 */
    UCSR0A = 0; UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
    UCSR0B = _BV(TXEN0);
    PORTB |= _BV(PB2);
    DDRB |= _BV(PB2) | _BV(PB3) | _BV(PB5);
    DDRB &= ~_BV(PB4);
    /* SPI modo 0, MSB primero, 1 MHz. */
    SPCR = _BV(SPE) | _BV(MSTR) | _BV(SPR0); SPSR = 0;
    sei();
    _delay_ms(10);
    sensor_ok = 1;
    uint16_t test = 0;
    bool ok = read_reg(15, &test) && !(test & 4U) && ((test >> 4) & 3U) <= 1U;
    full_scale = ((test >> 4) & 3U) == 1U ? 300U : 100U;
    /* CRC permanece habilitado, XYZ con rango maximo de la variante A1/A2.
     * Configurar primero modo configuracion; luego activar conversion continua. */
    ok = ok && transaction(0, 0, 0) && transaction(2, 0, 0) &&
         transaction(1, 0x01EA, 0) && transaction(0, 0x0020, 0);
    _delay_ms(10);
    sensor_ok = ok && sample();
    uart_puts(sensor_ok ? "READY\r\n" :
            (EXIGIR_SENSOR ? "ERR:SENSOR_RESET_OR_WIRING\r\n" : "READY:TEST_WITHOUT_SENSOR\r\n"));
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        wdt_reset();
        WDTCSR = _BV(WDCE) | _BV(WDE);
        WDTCSR = _BV(WDIE) | _BV(WDP2) | _BV(WDP0); /* ~500 ms */
    }
}


int main(void) {
    init();
    if (sensor_ok && !sample()) sensor_ok = 0;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (!watchdog_fault && (sensor_ok || !EXIGIR_SENSOR)) {
            remaining = TIEMPO_SEGUNDOS * 1000UL;
            ramp_ticks = 0;
            TCNT0 = 0; TIFR0 = _BV(OCF0A); /* nuevo intervalo de 1 ms */
            running = 1;
        }
    }
    uart_puts(running ? "RUNNING\r\n" : "ERR:START\r\n");
    uint32_t last_sample = now(), last_send = last_sample;
    for (;;) {
        wdt_reset();
        if (watchdog_fault) {
            stop(); uart_puts("ERR:WATCHDOG_RESET_REQUIRED\r\n");
            for (;;) { } /* salida desconectada; requiere reset manual */
        }
        if (finished) { finished = 0; uart_puts("FINISHED\r\n"); }
        uint32_t t = now();
        if (sensor_ok && t - last_sample >= MUESTREO_MS) {
            last_sample = t;
            if (!sample()) {
                sensor_ok = 0;
                if (EXIGIR_SENSOR) stop();
                uart_puts(EXIGIR_SENSOR ? "ERR:SENSOR\r\n" : "WARN:SENSOR_TEST_CONTINUES\r\n");
            }
        }
        if (sensor_ok && t - last_send >= ENVIO_MS) {
            last_send = t; print_field_mt();
        }
    }
}
