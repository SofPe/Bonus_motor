#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"

// Segmentos del display (ánodo común: 0 = encendido) 
#define PIN_SEG_A  33
#define PIN_SEG_B  14
#define PIN_SEG_C  16
#define PIN_SEG_D  17
#define PIN_SEG_E  18
#define PIN_SEG_F  19
#define PIN_SEG_G  21

// Enable de 7 segmentos
#define PIN_DIG_0  23
#define PIN_DIG_1  25
#define PIN_DIG_2  26

// LEDs  
#define PIN_LED_ROJO     27
#define PIN_LED_VERDE  22

// Pulsadores
#define PIN_PULS_DER  32
#define PIN_PULS_IZQ  13

// Potenciometro
#define CANAL_POT  ADC_CHANNEL_6


// Pines de canal P
#define PIN_GATE_PA   4    
#define PIN_GATE_PB   5  
  
// Pines canal N
#define PIN_GATE_NA   2    
#define PIN_GATE_NB  15    

#define FRECUENCIA_PWM     5000
#define DUTY_MAXIMO        1023
#define PAUSA_CAMBIO_MS    500
#define DEAD_TIME_MS       2     
#define REFRESCO_DIGITO_MS 5
#define PERIODO_LAZO_MS    10
#define TOTAL_DIGITOS      3
#define TOTAL_SEGMENTOS    7
#define RESOLUCION_ADC     4095

#define BIT_PIN(p)  (1ULL << (p))

static const int patron_digito[10][TOTAL_SEGMENTOS] = {
    {0,0,0,0,0,0,1},  
    {1,0,0,1,1,1,1},  
    {0,0,1,0,0,1,0},  
    {0,0,0,0,1,1,0},  
    {1,0,0,1,1,0,0},  
    {0,1,0,0,1,0,0},  
    {0,1,0,0,0,0,0},  
    {0,0,0,1,1,1,1},  
    {0,0,0,0,0,0,0},  
    {0,0,0,0,1,0,0},  
};

static const gpio_num_t pines_seg[TOTAL_SEGMENTOS] = {
    PIN_SEG_A, PIN_SEG_B, PIN_SEG_C, PIN_SEG_D,
    PIN_SEG_E, PIN_SEG_F, PIN_SEG_G
};

static const gpio_num_t pines_dig[TOTAL_DIGITOS] = {
    PIN_DIG_0, PIN_DIG_1, PIN_DIG_2
};

static adc_oneshot_unit_handle_t handle_adc;

static int sentido_vigente  = 0;   // 0 = derecha, 1 = izquierda 
static int sentido_pedido   = 0;
static bool en_transicion   = false;
static int64_t ts_fin_pausa = 0;

static volatile int valor_display = 0;

static void segmentos_off(void)
{
    int i = 0;
    while (i < TOTAL_SEGMENTOS) {
        gpio_set_level(pines_seg[i], 1);
        i++;
    }
}

static void digitos_off(void)
{
    int i = 0;
    while (i < TOTAL_DIGITOS) {
        gpio_set_level(pines_dig[i], 0);
        i++;
    }
}

static void cargar_patron(int cifra)
{
    int i = 0;
    while (i < TOTAL_SEGMENTOS) {
        gpio_set_level(pines_seg[i], patron_digito[cifra][i]);
        i++;
    }
}


static void tarea_multiplex(void *arg)
{
    (void)arg;
    int cifras[TOTAL_DIGITOS];

    while (true) {
        int captura = valor_display;

        cifras[0] = captura / 100;
        cifras[1] = (captura / 10) % 10;
        cifras[2] = captura % 10;

        int d = 0;
        while (d < TOTAL_DIGITOS) {
            digitos_off();
            segmentos_off();
            cargar_patron(cifras[d]);
            gpio_set_level(pines_dig[d], 1);
            vTaskDelay(pdMS_TO_TICKS(REFRESCO_DIGITO_MS));
            d++;
        }
    }
}

static void indicar_derecha(void)
{
    gpio_set_level(PIN_LED_ROJO, 1);
    gpio_set_level(PIN_LED_VERDE, 0);
}

static void indicar_izquierda(void)
{
    gpio_set_level(PIN_LED_ROJO, 0);
    gpio_set_level(PIN_LED_VERDE, 1);
}

static void configurar_adc(void)
{
    adc_oneshot_unit_init_cfg_t cfg_unidad = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_new_unit(&cfg_unidad, &handle_adc);

    adc_oneshot_chan_cfg_t cfg_canal = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten    = ADC_ATTEN_DB_12,
    };
    adc_oneshot_config_channel(handle_adc, CANAL_POT, &cfg_canal);
}

static int obtener_lectura_adc(void)
{
    int lectura = 0;
    adc_oneshot_read(handle_adc, CANAL_POT, &lectura);
    return lectura;
}

static void configurar_pwm(void)
{
    ledc_timer_config_t cfg_timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz         = FRECUENCIA_PWM,
    };
    ledc_timer_config(&cfg_timer);

    ledc_channel_config_t canal_na = {
        .gpio_num   = PIN_GATE_NA,
        .channel    = LEDC_CHANNEL_0,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
    };
    ledc_channel_config(&canal_na);

    ledc_channel_config_t canal_nb = {
        .gpio_num   = PIN_GATE_NB,
        .channel    = LEDC_CHANNEL_1,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
    };
    ledc_channel_config(&canal_nb);
}


static void puente_h_off(void)
{
    // Primero los lado bajo (PWM a cero)
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);

    // Luego los lado alto (GPIO a bajo = opto apagado) 
    gpio_set_level(PIN_GATE_PA, 0);
    gpio_set_level(PIN_GATE_PB, 0);
}

static void puente_h_aplicar(int sentido, int ciclo)
{
    puente_h_off();

    vTaskDelay(pdMS_TO_TICKS(DEAD_TIME_MS));

    if (sentido == 0) {
        gpio_set_level(PIN_GATE_PA, 1);

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, ciclo);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    } else {
        gpio_set_level(PIN_GATE_PB, 1);

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, ciclo);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
}

void app_main(void)
{
    gpio_config_t cfg_salidas = {
        .mode         = GPIO_MODE_OUTPUT,
        .pin_bit_mask =
            BIT_PIN(PIN_SEG_A)  | BIT_PIN(PIN_SEG_B)  | BIT_PIN(PIN_SEG_C)  |
            BIT_PIN(PIN_SEG_D)  | BIT_PIN(PIN_SEG_E)  | BIT_PIN(PIN_SEG_F)  |
            BIT_PIN(PIN_SEG_G)  |
            BIT_PIN(PIN_DIG_0)  | BIT_PIN(PIN_DIG_1)  | BIT_PIN(PIN_DIG_2)  |
            BIT_PIN(PIN_LED_ROJO) | BIT_PIN(PIN_LED_VERDE) |
            BIT_PIN(PIN_GATE_PA)| BIT_PIN(PIN_GATE_PB),
    };
    gpio_config(&cfg_salidas);

    gpio_config_t cfg_entradas = {
        .mode         = GPIO_MODE_INPUT,
        .pin_bit_mask = BIT_PIN(PIN_PULS_DER) | BIT_PIN(PIN_PULS_IZQ),
        .pull_up_en   = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&cfg_entradas);

    configurar_adc();
    configurar_pwm();
    indicar_derecha();

    puente_h_off();

    xTaskCreatePinnedToCore(
        tarea_multiplex, "mux_display", 2048, NULL, 2, NULL, 1
    );

    int prev_der = 1;
    int prev_izq = 1;

    while (true) {

        int crudo = obtener_lectura_adc();
        valor_display = (crudo * 100) / RESOLUCION_ADC;
        int ciclo_duty = (crudo * DUTY_MAXIMO) / RESOLUCION_ADC;

        int estado_der = gpio_get_level(PIN_PULS_DER);
        int estado_izq = gpio_get_level(PIN_PULS_IZQ);

        if (prev_der == 1 && estado_der == 0) {
            sentido_pedido = 0;
            indicar_derecha();
        }

        if (prev_izq == 1 && estado_izq == 0) {
            sentido_pedido = 1;
            indicar_izquierda();
        }

        prev_der = estado_der;
        prev_izq = estado_izq;

        int64_t ahora = esp_timer_get_time() / 1000;

        if (!en_transicion && sentido_pedido != sentido_vigente) {
            puente_h_off();
            en_transicion = true;
            ts_fin_pausa  = ahora + PAUSA_CAMBIO_MS;
        }

        if (en_transicion) {
            if (ahora >= ts_fin_pausa) {
                sentido_vigente = sentido_pedido;
                en_transicion   = false;
            } else {
                puente_h_off();
                vTaskDelay(pdMS_TO_TICKS(PERIODO_LAZO_MS));
                continue;
            }
        }

        puente_h_aplicar(sentido_vigente, ciclo_duty);

        vTaskDelay(pdMS_TO_TICKS(PERIODO_LAZO_MS));
    }
}