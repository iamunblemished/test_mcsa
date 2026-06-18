#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#define UART_DEVICE_NODE DT_CHOSEN(zephyr_shell_uart)
#define PAYLOAD_SIZE 1024
#define SAMPLE_RATE 1024

static const struct device *const uart_dev = DEVICE_DT_GET(UART_DEVICE_NODE);
static uint8_t rx_buf[PAYLOAD_SIZE];
static int rx_ptr = 0;

/* The Goertzel Algorithm: Extracts the amplitude of a specific target frequency */
float goertzel_mag(uint8_t* data, int num_samples, int target_freq, int sample_rate) {
    int k = (int)(0.5 + ((float)num_samples * target_freq) / sample_rate);
    float omega = (2.0f * 3.14159265f * k) / num_samples;
    float cosine = cosf(omega);
    float coeff = 2.0f * cosine;
    float q0 = 0, q1 = 0, q2 = 0;

    for(int i = 0; i < num_samples; i++) {
        /* Subtract 127 to remove the DC offset and recenter the wave at 0 */
        float sample = (float)data[i] - 127.0f;
	//float sample = (float)data[i];
        q0 = coeff * q1 - q2 + sample;
        q2 = q1;
        q1 = q0;
    }
    float mag2 = (q1 * q1) + (q2 * q2) - (q1 * q2 * coeff);
    return sqrtf(mag2);
}

void uart_cb(const struct device *dev, void *user_data)
{
    if (!uart_irq_update(dev)) return;

    if (uart_irq_rx_ready(dev)) {
        int recv_len = uart_fifo_read(dev, &rx_buf[rx_ptr], PAYLOAD_SIZE - rx_ptr);
        rx_ptr += recv_len;

        if (rx_ptr >= PAYLOAD_SIZE) {
            
            /* Calculate the physical magnitudes */
            float mag_50hz = goertzel_mag(rx_buf, PAYLOAD_SIZE, 50, SAMPLE_RATE);
            float mag_75hz = goertzel_mag(rx_buf, PAYLOAD_SIZE, 75, SAMPLE_RATE);

            /* Print the results out to the serial monitor */
            printk("FUNDAMENTAL (50Hz): %.2f | FAULT (75Hz): %.2f\n", mag_50hz, mag_75hz);

            /* Send acknowledgment back to Simulink to keep the loop alive */
            char ack_msg[32] = "DSP Processed Data\r\n";
            for (int i = 0; i < strlen(ack_msg); i++) {
                uart_poll_out(dev, ack_msg[i]);
            }

            rx_ptr = 0;
        }
    }
}

int main(void)
{
    if (!device_is_ready(uart_dev)) return 0;
    uart_irq_callback_set(uart_dev, uart_cb);
    uart_irq_rx_enable(uart_dev);
    
    printk("LPC55S69 Goertzel DSP Booted.\n");
    while (1) { k_sleep(K_MSEC(1000)); }
    return 0;
}
