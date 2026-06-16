/*
 * PSI3441 - Atividade 6 - Threads
 *
 * Integra, na FRDM-KL25Z (Zephyr), tres exemplos: leitura de ADC, acelerometro
 * MMA8451Q (I2C) e botao com interrupcao. Cada leitura roda em sua propria
 * thread, e o botao alterna o modo de exibicao.
 *
 *   - Thread do ADC          : le e exibe o ADC a cada 500 ms.
 *   - Thread do acelerometro : le e exibe X, Y, Z a cada 1000 ms (so no modo completo).
 *   - Botao (PTA16 / sw0)    : a cada aperto, alterna entre:
 *         Modo ADC      -> exibe apenas o ADC
 *         Modo Completo -> exibe o ADC e o acelerometro
 *
 * Observacao importante: a rotina de interrupcao do botao NAO imprime nada
 * (print dentro de interrupcao e muito pesado); ela so troca o modo. A
 * impressao fica por conta das threads.
 *
 * Ligacoes:
 *   - Entrada analogica do ADC: pino A2 (PTB2 = ADC0_SE12).
 *   - Botao: entre PTA16 e GND (pull-up interno; aperto = nivel baixo).
 *   - Acelerometro MMA8451Q: ja embarcado na placa (I2C0).
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <stdlib.h>

/* ===================== Modo de exibicao (alternado pelo botao) ===================== */
enum { MODO_ADC, MODO_COMPLETO };
static volatile int modo = MODO_ADC;

/* ===================== ADC: canal 12 = ADC0_SE12 = PTB2 = A2 ===================== */
#define ADC_RES_BITS   12
#define ADC_VREF_MV    3300
#define ADC_CANAL      12

static const struct device *const adc_dev = DEVICE_DT_GET(DT_NODELABEL(adc0));
static int16_t adc_amostra;
static const struct adc_channel_cfg adc_cfg = {
	.gain             = ADC_GAIN_1,
	.reference        = ADC_REF_INTERNAL,
	.acquisition_time = ADC_ACQ_TIME_DEFAULT,
	.channel_id       = ADC_CANAL,
	.differential     = 0,
};
static struct adc_sequence adc_seq = {
	.channels    = BIT(ADC_CANAL),
	.buffer      = &adc_amostra,
	.buffer_size = sizeof(adc_amostra),
	.resolution  = ADC_RES_BITS,
};

/* ===================== Acelerometro MMA8451Q (I2C, ja no devicetree) ============== */
static const struct device *const accel_dev = DEVICE_DT_GET(DT_ALIAS(accel0));

/* ===================== Botao (sw0 = PTA16) por interrupcao ======================== */
static const struct gpio_dt_spec botao = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static struct gpio_callback botao_cb;

/* ISR do botao: SO alterna o modo (sem printk - interrupcao tem que ser leve). */
static void botao_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	static uint32_t ultimo_ms;
	uint32_t agora = k_uptime_get_32();
	if ((agora - ultimo_ms) < 200u) {     /* debounce simples de 200 ms */
		return;
	}
	ultimo_ms = agora;

	modo = (modo == MODO_ADC) ? MODO_COMPLETO : MODO_ADC;
}

/* ===================== Threads ===================== */
#define STACK_SZ     1024
#define PRIO_ADC     5
#define PRIO_ACCEL   5      /* Passo 6: as duas threads comecam com a MESMA prioridade. */

/* Thread do ADC: le e exibe a cada 500 ms (nos dois modos). */
static void thread_adc(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);

	adc_channel_setup(adc_dev, &adc_cfg);

	while (1) {
		if (adc_read(adc_dev, &adc_seq) == 0) {
			int32_t mv = adc_amostra;
			adc_raw_to_millivolts(ADC_VREF_MV, ADC_GAIN_1, ADC_RES_BITS, &mv);
			printk("[ADC] %d raw  ->  %d mV\n", adc_amostra, mv);
		} else {
			printk("[ADC] falha na leitura\n");
		}
		k_msleep(500);
	}
}

/* Thread do acelerometro: le e exibe X/Y/Z a cada 1000 ms (so no modo completo). */
static void thread_accel(void *a, void *b, void *c)
{
	ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
	struct sensor_value x, y, z;

	while (1) {
		if (modo == MODO_COMPLETO) {
			if (sensor_sample_fetch(accel_dev) == 0) {
				sensor_channel_get(accel_dev, SENSOR_CHAN_ACCEL_X, &x);
				sensor_channel_get(accel_dev, SENSOR_CHAN_ACCEL_Y, &y);
				sensor_channel_get(accel_dev, SENSOR_CHAN_ACCEL_Z, &z);
				printk("[ACC] X: %d.%06d  Y: %d.%06d  Z: %d.%06d (m/s^2)\n",
				       x.val1, abs(x.val2), y.val1, abs(y.val2), z.val1, abs(z.val2));
			} else {
				printk("[ACC] falha na leitura\n");
			}
		}
		k_msleep(1000);
	}
}

K_THREAD_DEFINE(adc_tid,   STACK_SZ, thread_adc,   NULL, NULL, NULL, PRIO_ADC,   0, 0);
K_THREAD_DEFINE(accel_tid, STACK_SZ, thread_accel, NULL, NULL, NULL, PRIO_ACCEL, 0, 0);

int main(void)
{
	printk("\nPSI3441 - Atividade 6 (Threads): ADC + acelerometro + botao\n");

	if (!device_is_ready(adc_dev)) {
		printk("ERRO: ADC nao pronto\n");
	}
	if (!device_is_ready(accel_dev)) {
		printk("ERRO: acelerometro nao pronto\n");
	}

	/* Botao com interrupcao na borda de aperto */
	if (device_is_ready(botao.port)) {
		gpio_pin_configure_dt(&botao, GPIO_INPUT | GPIO_PULL_UP);
		gpio_pin_interrupt_configure_dt(&botao, GPIO_INT_EDGE_TO_ACTIVE);
		gpio_init_callback(&botao_cb, botao_isr, BIT(botao.pin));
		gpio_add_callback(botao.port, &botao_cb);
	} else {
		printk("ERRO: botao nao pronto\n");
	}

	printk("Modo inicial: ADC. Aperte o botao (PTA16) para alternar ADC <-> Completo.\n");
	return 0;
}
