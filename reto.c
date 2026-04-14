#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/timer.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

/* ─────────────────────────────────────────────────────────────
 *  MAPA DE PINES
 * ───────────────────────────────────────────────────────────── */

// Segmentos (compartidos entre los 3 dígitos)
#define SEG_A       23
#define SEG_B       22
#define SEG_C       27
#define SEG_D       19
#define SEG_E       18
#define SEG_F       5
#define SEG_G       17

// Habilitación de dígitos (cátodo común → HIGH = encendido)
#define DIG_CENTENAS    16
#define DIG_DECENAS     4
#define DIG_UNIDADES    32
// Entradas
#define BTN_IZQ     25   // Pulsador giro izquierda
#define BTN_DER     33     // Pulsador giro derecha
// Indicadores de dirección
#define LED_IZQ     15       // Verde: giro izquierda activo
#define LED_DER     14       // Rojo:  giro derecha activo
// Control de puente H
#define OPTO_IZQ    13      // Optoacoplador canal izquierda
#define OPTO_DER    12      // Optoacoplador canal derecha
#define PWM_MOTOR   26      // Señal PWM al puente H (no reutilizar)

// ADC
#define ADC_CANAL   ADC_CHANNEL_6   // GPIO34 — potenciómetro

/* ─────────────────────────────────────────────────────────────
 *  PARÁMETROS
 * ───────────────────────────────────────────────────────────── */

#define FRENO_MS        1000    // Tiempo de freno al cambiar dirección
#define SAMPLE_US       1000    // Período de muestreo del ADC (µs)
#define PWM_FREQ_HZ     500     // Frecuencia PWM — compatible con 4N25
#define PWM_RESOLUCION  LEDC_TIMER_12_BIT   // Rango: 0–4095

/* ─────────────────────────────────────────────────────────────
 *  TABLA DE DÍGITOS — 7 segmentos (cátodo común, activo HIGH)
 *  Orden: a, b, c, d, e, f, g
 * ───────────────────────────────────────────────────────────── */
static const bool DIGITOS[10][7] = {
    {0,0,0,0,0,0,1},   // 0
    {1,0,0,1,1,1,1},   // 1
    {0,0,1,0,0,1,0},   // 2
    {0,0,0,0,1,1,0},   // 3
    {1,0,0,1,1,0,0},   // 4
    {0,1,0,0,1,0,0},   // 5
    {0,1,0,0,0,0,0},   // 6
    {0,0,0,1,1,1,1},   // 7
    {0,0,0,0,0,0,0},   // 8
    {0,0,0,0,1,0,0}    // 9
};

static const int SEGMENTOS[7] = {
    SEG_A, SEG_B, SEG_C, SEG_D, SEG_E, SEG_F, SEG_G
};

static const int DIGITO_PINS[3] = {
    DIG_CENTENAS, DIG_DECENAS, DIG_UNIDADES
};

/* ─────────────────────────────────────────────────────────────
 *  ESTADO GLOBAL
 * ───────────────────────────────────────────────────────────── */
static volatile bool    flag_mux     = false;   // ISR timer → multiplexar display
static volatile bool    flag_btn_izq = false;   // ISR botón izquierda
static volatile bool    flag_btn_der = false;   // ISR botón derecha

static volatile int     dig_cen = 0;            // Dígito centenas del display
static volatile int     dig_dec = 0;            // Dígito decenas
static volatile int     dig_uni = 0;            // Dígito unidades

static volatile int     dir_actual = 0;         // 0 = izquierda | 1 = derecha
static          uint8_t dig_activo = 0;         // Dígito actualmente encendido

/* ─────────────────────────────────────────────────────────────
 *  RUTINAS DE INTERRUPCIÓN
 * ───────────────────────────────────────────────────────────── */

/** Timer TIMER_GROUP_0 / TIMER_1 → dispara multiplexado del display */
static bool IRAM_ATTR isr_timer_mux(void *args) {
    flag_mux = true;
    return false;
}

/** Botón izquierda con debounce por hardware (timer en µs) */
static void IRAM_ATTR isr_btn_izq(void *arg) {
    static uint64_t ultimo = 0;
    uint64_t ahora = 0;
    timer_get_counter_value(TIMER_GROUP_1, TIMER_1, &ahora);
    if (ahora - ultimo > 200000) {   // >200 ms entre pulsaciones
        ultimo = ahora;
        flag_btn_izq = true;
    }
}

/** Botón derecha con debounce por hardware */
static void IRAM_ATTR isr_btn_der(void *arg) {
    static uint64_t ultimo = 0;
    uint64_t ahora = 0;
    timer_get_counter_value(TIMER_GROUP_1, TIMER_1, &ahora);
    if (ahora - ultimo > 200000) {
        ultimo = ahora;
        flag_btn_der = true;
    }
}

/* ─────────────────────────────────────────────────────────────
 *  CONTROL DE DIRECCIÓN
 * ───────────────────────────────────────────────────────────── */

/**
 * Cambia el sentido de giro con freno protector.
 *
 * Secuencia:
 *   1. Cortar PWM → motor pierde potencia
 *   2. Apagar ambos optos → freno pasivo
 *   3. Esperar FRENO_MS ms → el motor frena mecánicamente
 *   4. Activar el opto del nuevo sentido
 *   5. Actualizar LEDs indicadores
 *
 * @param nueva_dir  0 = izquierda | 1 = derecha
 */
static void cambiar_direccion(int nueva_dir) {

    // 1 — Cortar PWM inmediatamente
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

    // 2 — Apagar ambos optos (rueda libre)
    gpio_set_level(OPTO_IZQ, 0);
    gpio_set_level(OPTO_DER, 0);

    // 3 — Esperar a que el motor frene
    vTaskDelay(pdMS_TO_TICKS(FRENO_MS));

    // 4 y 5 — Activar nuevo sentido y actualizar LEDs
    if (nueva_dir == 0) {
        gpio_set_level(LED_IZQ,  1);
        gpio_set_level(LED_DER,  0);
        gpio_set_level(OPTO_IZQ, 1);
        gpio_set_level(OPTO_DER, 0);
    } else {
        gpio_set_level(LED_IZQ,  0);
        gpio_set_level(LED_DER,  1);
        gpio_set_level(OPTO_IZQ, 0);
        gpio_set_level(OPTO_DER, 1);
    }

    dir_actual = nueva_dir;
}

/* ─────────────────────────────────────────────────────────────
 *  APP MAIN
 * ───────────────────────────────────────────────────────────── */
void app_main(void) {

    /* ── 1. Timer de muestreo ADC (TIMER_GROUP_0 / TIMER_0) ── */
    timer_config_t cfg_adc = {
        .divider     = 80,              // 80 MHz / 80 = 1 MHz → 1 tick = 1 µs
        .counter_dir = TIMER_COUNT_UP,
        .counter_en  = TIMER_PAUSE,
        .alarm_en    = TIMER_ALARM_DIS,
        .auto_reload = TIMER_AUTORELOAD_DIS,
    };
    timer_init(TIMER_GROUP_0, TIMER_0, &cfg_adc);
    timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);
    timer_start(TIMER_GROUP_0, TIMER_0);

    /* ── 2. ADC con calibración ─────────────────────────────── */
    adc_oneshot_unit_handle_t adc_handle;
    adc_oneshot_new_unit(
        &(adc_oneshot_unit_init_cfg_t){ .unit_id = ADC_UNIT_1 },
        &adc_handle
    );
    adc_oneshot_config_channel(
        adc_handle, ADC_CANAL,
        &(adc_oneshot_chan_cfg_t){
            .bitwidth = ADC_BITWIDTH_DEFAULT,
            .atten    = ADC_ATTEN_DB_12,
        }
    );

    adc_cali_handle_t cali_handle;
    adc_cali_create_scheme_line_fitting(
        &(adc_cali_line_fitting_config_t){
            .unit_id  = ADC_UNIT_1,
            .atten    = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        },
        &cali_handle
    );

    /* ── 3. PWM (LEDC) → GPIO18 ─────────────────────────────── */
    ledc_timer_config(&(ledc_timer_config_t){
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = PWM_RESOLUCION,
        .freq_hz         = PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    });

    ledc_channel_config(&(ledc_channel_config_t){
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = PWM_MOTOR,
        .duty       = 0,
        .hpoint     = 0,
    });

    /* ── 4. Timer multiplexado display (TIMER_GROUP_0 / TIMER_1) */
    timer_config_t cfg_mux = {
        .divider     = 80,
        .counter_dir = TIMER_COUNT_UP,
        .counter_en  = TIMER_PAUSE,
        .alarm_en    = TIMER_ALARM_EN,
        .auto_reload = true,
    };
    timer_init(TIMER_GROUP_0, TIMER_1, &cfg_mux);
    timer_set_counter_value(TIMER_GROUP_0, TIMER_1, 0);
    timer_set_alarm_value(TIMER_GROUP_0, TIMER_1, 1000);  // cada 1 ms
    timer_isr_callback_add(TIMER_GROUP_0, TIMER_1, isr_timer_mux, NULL, 0);
    timer_enable_intr(TIMER_GROUP_0, TIMER_1);
    timer_start(TIMER_GROUP_0, TIMER_1);

    /* ── 5. Timer debounce botones (TIMER_GROUP_1 / TIMER_1) ─── */
    timer_config_t cfg_deb = {
        .divider     = 80,
        .counter_dir = TIMER_COUNT_UP,
        .counter_en  = TIMER_PAUSE,
        .alarm_en    = TIMER_ALARM_DIS,
        .auto_reload = false,
    };
    timer_init(TIMER_GROUP_1, TIMER_1, &cfg_deb);
    timer_set_counter_value(TIMER_GROUP_1, TIMER_1, 0);
    timer_start(TIMER_GROUP_1, TIMER_1);

    /* ── 6. Configurar GPIOs de salida ──────────────────────── */
    gpio_config(&(gpio_config_t){
        .pin_bit_mask =
            (1ULL << SEG_A) | (1ULL << SEG_B) | (1ULL << SEG_C) |
            (1ULL << SEG_D) | (1ULL << SEG_E) | (1ULL << SEG_F) |
            (1ULL << SEG_G) |
            (1ULL << DIG_CENTENAS) | (1ULL << DIG_DECENAS) | (1ULL << DIG_UNIDADES) |
            (1ULL << LED_IZQ) | (1ULL << LED_DER) |
            (1ULL << OPTO_IZQ) | (1ULL << OPTO_DER),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    });

    /* ── 7. Configurar botones con ISR ──────────────────────── */
    gpio_config(&(gpio_config_t){
        .pin_bit_mask = (1ULL << BTN_IZQ) | (1ULL << BTN_DER),
        .mode         = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    });
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BTN_IZQ, isr_btn_izq, NULL);
    gpio_isr_handler_add(BTN_DER, isr_btn_der, NULL);

    /* ── 8. Estado inicial — giro izquierda ─────────────────── */
    gpio_set_level(LED_IZQ,  1);
    gpio_set_level(LED_DER,  0);
    gpio_set_level(OPTO_IZQ, 1);
    gpio_set_level(OPTO_DER, 0);
    dir_actual = 0;

    /* ─────────────────────────────────────────────────────────
     *  LOOP PRINCIPAL
     * ───────────────────────────────────────────────────────── */
    uint64_t timer_adc = 0;
    int adc_raw = 0;

    while (1) {

        /* ── A. Muestreo ADC cada SAMPLE_US µs ─────────────── */
        timer_get_counter_value(TIMER_GROUP_0, TIMER_0, &timer_adc);
        if (timer_adc >= SAMPLE_US) {
            timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);

            adc_oneshot_read(adc_handle, ADC_CANAL, &adc_raw);

            // Actualizar PWM directamente con el raw del ADC
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, adc_raw);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

            // Calcular dígitos del display (0–100 %)
            int pct  = (adc_raw * 100) / 4095;
            dig_cen  = pct / 100;
            dig_dec  = (pct / 10) % 10;
            dig_uni  = 10;
        }

        /* ── B. Botón izquierda ─────────────────────────────── */
        if (flag_btn_izq) {
            flag_btn_izq = false;
            if (dir_actual != 0) {
                cambiar_direccion(0);
            }
        }

        /* ── C. Botón derecha ───────────────────────────────── */
        if (flag_btn_der) {
            flag_btn_der = false;
            if (dir_actual != 1) {
                cambiar_direccion(1);
            }
        }

        /* ── D. Multiplexado display ────────────────────────── */
        if (flag_mux) {
            flag_mux = false;

            // Apagar todos los dígitos antes de cambiar segmentos
            // (evita ghosting entre dígitos)
            gpio_set_level(DIG_CENTENAS, 0);
            gpio_set_level(DIG_DECENAS,  0);
            gpio_set_level(DIG_UNIDADES, 0);

            // Determinar qué dígito mostrar en este ciclo
            int valor_dig;
            if      (dig_activo == 0) valor_dig = dig_cen;
            else if (dig_activo == 1) valor_dig = dig_dec;
            else                      valor_dig = dig_uni;

            // Escribir segmentos
            for (int s = 0; s < 7; s++) {
                gpio_set_level(SEGMENTOS[s], DIGITOS[valor_dig][s]);
            }

            // Encender solo el dígito activo
            gpio_set_level(DIGITO_PINS[dig_activo], 1);

            dig_activo = (dig_activo + 1) % 3;
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}