/* ATmega328P, 16 MHz; PWM PB1/D9 40 kHz; SPI TMAG5170; UART 9600. */
#include <stdint.h>
#include <stdbool.h>
#ifndef F_CPU
#define F_CPU 16000000UL
#endif
#if F_CPU != 16000000UL
#error Este firmware requiere 16 MHz
#endif
#define MAX_DUTY 900U
#define MAX_SECONDS 300UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

/* Desactivar watchdog incluso tras reset por watchdog, antes de main. */
void early_watchdog(void) __attribute__((naked, section(".init3")));
void early_watchdog(void) { MCUSR = 0; wdt_disable(); }

static volatile uint32_t ticks, remaining;
static volatile uint8_t running, finished;
static volatile uint8_t sensor_ok, watchdog_fault;
static volatile uint8_t watchdog_latched;
/* Unidades: decimas de punto porcentual. Timer0: tick nominal de 1 ms. */
#define RAMP_INTERVAL_MS 10U
static volatile uint16_t active_duty, target_duty;
static volatile uint8_t ramp_ticks;
static void apply_duty_locked(uint16_t duty);
static int16_t xyz[3];
static uint16_t full_scale;
static uint32_t last_sample;
static uint32_t sample_sequence; /* incrementa solo al completar XYZ valido */
static uint32_t last_stream;
static bool streaming;
static void fw_puts(const char *s);
static volatile char rx[128];
static volatile uint8_t head, tail, rx_error;

static void format_mt(float field, char *text, uint8_t capacity) {
    int32_t scaled = (int32_t)(fabsf(field) * 1000.0f + 0.5f);
    snprintf(text, capacity, "%s%ld.%03u",
             field < 0.0f && scaled ? "-" : "",
             (long)(scaled / 1000L), (unsigned int)(scaled % 1000L));
}

static void print_field_mt(bool plotter) {
    float scale = (float)full_scale / 32768.0f;
    float x_mT = xyz[0] * scale, y_mT = xyz[1] * scale, z_mT = xyz[2] * scale;
    float total_mT = sqrtf(x_mT*x_mT + y_mT*y_mT + z_mT*z_mT);
    char x[16], y[16], z[16], total[16], text[100];
    format_mt(x_mT, x, sizeof x); format_mt(y_mT, y, sizeof y);
    format_mt(z_mT, z, sizeof z); format_mt(total_mT, total, sizeof total);
    if (plotter) {
        snprintf(text, sizeof text, "X_mT:%s\tY_mT:%s\tZ_mT:%s\tB_mT:%s\r\n",
                 x, y, z, total);
    } else {
        snprintf(text, sizeof text, "B_MT:X=%s,Y=%s,Z=%s,TOTAL=%s,FS_MT=%u\r\n",
                 x, y, z, total, full_scale);
    }
    fw_puts(text);
}

static void pwm_off(void) {
    TCCR1A &= ~(_BV(COM1A1) | _BV(COM1A0));
    PORTB &= ~_BV(PB1); /* desconectar OC1A: 0% real, sin pulsos residuales */
    OCR1A = 0;
}

/* Detencion inmediata: nunca aplicar una rampa en una parada o falla. */
static void cancel_ramp_locked(void) {
    target_duty = 0; active_duty = 0; ramp_ticks = 0;
    pwm_off();
}

/* Tick de 1 ms: rampa de 1 punto porcentual cada 10 ms. */
ISR(TIMER0_COMPA_vect) {
    ++ticks;
    if (!running) return;
    /* El tiempo programado incluye el arranque progresivo, como en R3. */
    if (!remaining || --remaining == 0) {
        cancel_ramp_locked(); running = 0; finished = 1;
        return;
    }
    if (active_duty == target_duty) { ramp_ticks = 0; return; }
    if (++ramp_ticks < RAMP_INTERVAL_MS) return;
    ramp_ticks = 0;
    int16_t delta = (int16_t)target_duty - (int16_t)active_duty;
    if (delta > 10) delta = 10;
    if (delta < -10) delta = -10;
    apply_duty_locked((uint16_t)((int16_t)active_duty + delta));
}

ISR(USART_RX_vect) {
    uint8_t status = UCSR0A;
    char c = UDR0;
    uint8_t next = (head + 1U) & 127U;
    if ((status & (_BV(FE0) | _BV(DOR0) | _BV(UPE0))) || next == tail) {
        rx_error = 1; cancel_ramp_locked(); running = 0; remaining = 0;
    } else { rx[head] = c; head = next; }
}

ISR(WDT_vect) {
    cancel_ramp_locked(); running = 0; remaining = 0; sensor_ok = 0;
    watchdog_fault = 1; watchdog_latched = 1;
    /* Solo interrupcion: evita que un reset reinicie el ensayo manual. */
    wdt_disable();
}

static uint32_t now(void) {
    uint32_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { value = ticks; }
    return value;
}

static void fw_puts(const char *s) {
    while (*s) {
        /* Timer y RX siguen activos durante transmision. */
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

/* XYZ secuencial: no garantiza simultaneidad. */
static bool sample(void) {
    uint16_t raw;
    int16_t pending[3];
    if (!check_config()) return false;

    for (uint8_t axis = 0; axis < 3; ++axis) {
        if (!read_reg(9U + axis, &raw)) return false;
        pending[axis] = (int16_t)raw;
        if (pending[axis] >= 32400 || pending[axis] <= -32400) return false;
    }
    memcpy(xyz, pending, sizeof xyz);
    ++sample_sequence;
    return true;
}

static void fw_init(void) {
    cli();
    PORTB &= ~_BV(PB1); DDRB |= _BV(PB1); pwm_off();
    TCCR1A = _BV(WGM11);
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
    ICR1 = 399; TCNT1 = 0; /* 16 MHz / (1 * 400) = 40 kHz */
    TCCR0A = _BV(WGM01); TCCR0B = _BV(CS01) | _BV(CS00);
    OCR0A = 249; TCNT0 = 0; TIMSK0 = _BV(OCIE0A); /* 1 ms */
    UBRR0H = 0; UBRR0L = 103; /* 9600 8N1 */
    UCSR0A = 0; UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
    UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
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

    ok = ok && transaction(0, 0, 0) && transaction(2, 0, 0) &&
         transaction(1, 0x01EA, 0) && transaction(0, 0x0020, 0);
    _delay_ms(10);
    sensor_ok = ok && sample();
    last_sample = now();
    fw_puts(sensor_ok ? "READY\r\n" :
            "ERR:SENSOR_RESET_OR_WIRING\r\n");
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        wdt_reset();
        WDTCSR = _BV(WDCE) | _BV(WDE);
        WDTCSR = _BV(WDIE) | _BV(WDP2) | _BV(WDP0); /* ~500 ms */
    }
}

static void fw_stop(void) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        cancel_ramp_locked(); running = 0; remaining = 0; finished = 0;
    }
}

/* Llamar solo dentro de seccion atomica. */
static void apply_duty_locked(uint16_t duty) {
    active_duty = duty;
    if (!duty) { pwm_off(); return; }
    uint16_t high = (2U * duty + 2U) / 5U; /* Equivalente al redondeo R3. */
    if (!high) high = 1;
    OCR1A = high - 1U;
    TCCR1A = _BV(WGM11) | _BV(COM1A1);
}

static bool fw_set_duty(uint16_t duty) {
    if (duty > MAX_DUTY) return false;
    bool applied = false;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (running && !watchdog_latched && !rx_error &&
            sensor_ok) {
            /* Actualizar objetivo sin reiniciar el intervalo si ya hay rampa. */
            if (active_duty == target_duty) ramp_ticks = 0;
            target_duty = duty; applied = true;
        }
    }
    return applied;
}

static bool fw_start(uint16_t duty, uint32_t seconds) {
    if (watchdog_latched || running || !sensor_ok ||
        duty > MAX_DUTY || !seconds || seconds > MAX_SECONDS) return false;
    if (sensor_ok && !sample()) sensor_ok = 0;
    bool started = false;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        /* Armar tiempo y salida juntos: ninguna ISR puede intercalar una parada. */
        if (!running && !rx_error && !watchdog_latched &&
            sensor_ok) {
            cancel_ramp_locked();
            target_duty = duty;
            remaining = seconds * 1000UL; finished = 0;
            TCNT0 = 0; TIFR0 = _BV(OCF0A); running = 1;
            started = true;
        }
    }
    return started;
}

static void fw_poll(void) {
    wdt_reset();
    if (watchdog_fault) {
        watchdog_fault = 0; fw_puts("ERR:WATCHDOG_RESET_REQUIRED\r\n");
    }
    if (finished) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { finished = 0; }
        fw_puts("FINISHED\r\n");
    }
    uint32_t time = now();
    if (sensor_ok && (uint32_t)(time - last_sample) >= 100UL) {
        last_sample = time;
        if (!sample()) {
            sensor_ok = 0;
            fw_stop(); fw_puts("ERR:SENSOR\r\n");
        }
    }
    if (streaming && !sensor_ok) {
        streaming = false; fw_puts("ERR:STREAM_SENSOR\r\n");
    }
    if (streaming && (uint32_t)(time - last_stream) >= 200UL) {
        last_stream = time;
        print_field_mt(true);
    }
}

static bool fw_stream(bool enabled) {
    if (enabled && !sensor_ok) return false;
    streaming = enabled; last_stream = now();
    return true;
}

static void fw_status(void) {
    char text[96]; uint32_t left; uint16_t duty; uint8_t is_running, ok;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        left = remaining; is_running = running; duty = active_duty; ok = sensor_ok;
    }
    snprintf(text, sizeof text, "%s,DUTY_X10=%u,LEFT_MS=%lu,SENSOR=%s\r\n",
             is_running ? "RUNNING" : "WAITING", is_running ? duty : 0,
             (unsigned long)left, ok ? "OK" : "FAULT");
    fw_puts(text);
}

static void fw_field(void) {
    if (!sensor_ok) { fw_puts("ERR:SENSOR\r\n"); return; }
    print_field_mt(false);
}

static int8_t fw_line(char *out, uint8_t capacity) {
    static uint8_t used, discard;
    uint8_t error;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        error = rx_error;
        if (error) { tail = head; rx_error = 0; }
    }
    if (error) { used = 0; discard = 1; return -1; }
    /* Presupuesto acotado: nunca bloquear esperando el fin de linea. */
    for (uint8_t count = 0; count < 64 && tail != head; ++count) {
        char c = rx[tail]; tail = (tail + 1U) & 127U;
        if (c == '\r' || c == '\n') {
            if (discard) { discard = 0; used = 0; }
            else if (used) {
                out[used] = 0; used = 0; return 1;
            }
        } else if (!discard) {
            if (c < 32 || c > 126 || used >= capacity - 1U) {
                used = 0; discard = 1; fw_stop(); return -1;
            }
            out[used++] = c;
        }
    }
    return 0;
}

static bool parse_run_field(const char *line, uint16_t *seconds, float *field_mT) {
    if (!line || !seconds || !field_mT) return false;
    if (*line == 'A') {
        if (strncmp(line, "AT+RUN=", 7) != 0) return false;
        line += 7;
    }
    uint16_t t = 0, whole = 0;
    uint8_t n = 0;
    while (*line >= '0' && *line <= '9') {
        if (++n > 3) return false;
        t = t * 10U + (uint8_t)(*line++ - '0');
    }
    if (n < 2 || *line != 's' || t < 10U) return false;
    ++line;
    n = 0;
    while (*line >= '0' && *line <= '9') {
        if (++n > 3) return false;
        whole = whole * 10U + (uint8_t)(*line++ - '0');
    }
    if (!n) return false;
    uint32_t frac = 0, divisor = 1;
    if (*line == '.') {
        ++line; n = 0;
        while (*line >= '0' && *line <= '9') {
            if (++n > 6) return false;
            frac = frac * 10UL + (uint8_t)(*line++ - '0');
            divisor *= 10UL;
        }
        if (!n) return false;
    }
    if (*line) return false;
    *seconds = t;
    *field_mT = (float)whole + (float)frac / (float)divisor;
    return true;
}

#define CONTROL_MIN_FIELD_MT 7.823333f
#define CONTROL_MAX_FIELD_MT 71.916667f
#define CONTROL_MAX_DUTY_X10 MAX_DUTY
static float reference_mT;
static uint32_t control_sample_sequence, control_time;

static float measured_field_mT(void) {
    float scale = (float)full_scale / 32768.0f;
    float x = xyz[0] * scale, y = xyz[1] * scale, z = xyz[2] * scale;
    /* Cambiar por eje axial si esa es la variable que se valida para el control. */
    return sqrtf(x*x + y*y + z*z);
}

static void control_reset(void) {
    /* TODO: inicializar estados del futuro regulador antes de cada tratamiento. */
}

/* Implementar aqui el regulador; hasta entonces el PWM no se habilita. */
static bool control_step(float reference, float measured, uint32_t dt_ms,
                         uint16_t *duty_x10) {

    (void)reference; (void)measured; (void)dt_ms;
    if (duty_x10) *duty_x10 = 0;
    return false; /* Plantilla sin regulador: impedir energizacion. */
}

static void start_field(float field_mT, uint16_t seconds) {
    uint16_t duty = 0;
    if (!(field_mT >= CONTROL_MIN_FIELD_MT && field_mT <= CONTROL_MAX_FIELD_MT)) {
        fw_puts("ERR:FIELD_RANGE\r\n"); return;
    }
    if (!sensor_ok || !sample()) {
        sensor_ok = 0; fw_stop(); fw_puts("ERR:SENSOR\r\n"); return;
    }
    control_reset();
    if (!control_step(field_mT, measured_field_mT(), 0, &duty)) {
        fw_stop(); fw_puts("ERR:CONTROL_NOT_IMPLEMENTED_OR_INVALID\r\n"); return;
    }
    if (duty > CONTROL_MAX_DUTY_X10) {
        fw_stop(); fw_puts("ERR:CONTROL_DUTY_RANGE\r\n"); return;
    }
    reference_mT = field_mT;
    if (fw_start(duty, seconds)) {
        control_sample_sequence = sample_sequence;
        control_time = now();
        fw_puts("RUNNING\r\n"); fw_status();
    } else { fw_stop(); fw_puts("ERR:START\r\n"); }
}

static void control_tick(void) {
    if (!running) return;
    if (!sensor_ok) { fw_stop(); fw_puts("ERR:SENSOR\r\n"); return; }

    if (control_sample_sequence == sample_sequence) return;
    uint32_t time = now();
    uint32_t dt = time - control_time;
    if (!dt) return;
    control_sample_sequence = sample_sequence;
    control_time = time;
    uint16_t duty = 0;
    if (!control_step(reference_mT, measured_field_mT(), dt, &duty) ||
        duty > CONTROL_MAX_DUTY_X10 || !fw_set_duty(duty)) {
        fw_stop(); fw_puts("ERR:CONTROL\r\n");
    }
}

static void command(const char *line) {
    uint16_t seconds;
    float field_mT;
    if (!strcmp(line, "AT")) fw_puts("OK\r\n");
    else if (!strcmp(line, "AT+STOP")) { fw_stop(); fw_puts("STOPPED\r\n"); }
    else if (!strcmp(line, "AT+B?")) fw_field();
    else if (!strcmp(line, "AT+STATUS?")) fw_status();
    else if (!strcmp(line, "AT+STREAM=0")) { fw_stream(false); fw_puts("OK\r\n"); }
    else if (!strcmp(line, "AT+STREAM=1"))
        fw_puts(fw_stream(true) ? "OK\r\n" : "ERR:SENSOR\r\n");
    else if (parse_run_field(line, &seconds, &field_mT)) {
        if (running) fw_puts("ERR:BUSY\r\n");
        else if (seconds > MAX_SECONDS) fw_puts("ERR:TIME_RANGE\r\n");
        else start_field(field_mT, seconds);
    } else fw_puts("ERR:COMMAND\r\n");
}
int main(void) {
    fw_init();
    fw_stream(true); /* AT+STREAM=0 desactiva la salida periodica. */
    char line[64];
    for (;;) {
        fw_poll();
        control_tick();
        int8_t result = fw_line(line, sizeof line);
        if (result < 0) { fw_stop(); fw_puts("ERR:RX_RESEND_LINE\r\n"); }
        else if (result > 0) command(line);
    }
}
