#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#define UART_DEVICE_NODE DT_CHOSEN(zephyr_shell_uart)
#define PAYLOAD_SIZE 1024
#define SAMPLE_RATE 1024

/* Hardware Pointers and Buffers */
static const struct device *const uart_dev = DEVICE_DT_GET(UART_DEVICE_NODE);
static uint8_t rx_buf[PAYLOAD_SIZE];
static int rx_ptr = 0;

/* Global Lookup Table for the Windowing Function */
float hann_window[PAYLOAD_SIZE];

/* Initialize the Hann Window ONCE to save CPU cycles inside the interrupt */
void init_hann_window() {
    for (int i = 0; i < PAYLOAD_SIZE; i++) {
        hann_window[i] = 0.5f * (1.0f - cosf((2.0f * 3.14159265f * i) / (PAYLOAD_SIZE - 1)));
    }
}

/* The Goertzel Algorithm: Extracts the amplitude of a specific target frequency */
float goertzel_mag(float* windowed_data, int num_samples, float target_freq, int sample_rate) {
    int k = (int)(0.5 + ((float)num_samples * target_freq) / sample_rate);
    float omega = (2.0f * 3.14159265f * k) / num_samples;
    float cosine = cosf(omega);
    float coeff = 2.0f * cosine;
    float q0 = 0, q1 = 0, q2 = 0;

    for(int i = 0; i < num_samples; i++) {
        q0 = coeff * q1 - q2 + windowed_data[i];
        q2 = q1;
        q1 = q0;
    }
    float mag2 = (q1 * q1) + (q2 * q2) - (q1 * q2 * coeff);
    return sqrtf(mag2);
}

/* Hardware UART Interrupt: Triggers when Simulink data arrives */
void uart_cb(const struct device *dev, void *user_data)
{
    if (!uart_irq_update(dev)) return;

    if (uart_irq_rx_ready(dev)) {
        int recv_len = uart_fifo_read(dev, &rx_buf[rx_ptr], PAYLOAD_SIZE - rx_ptr);
        rx_ptr += recv_len;

        /* When the 1-second payload buffer is exactly full */
        if (rx_ptr >= PAYLOAD_SIZE) {
            float windowed_data[PAYLOAD_SIZE];

            /* 1. Remove 8-bit DC Offset and Apply the Hann Window */
            for(int i = 0; i < PAYLOAD_SIZE; i++) {
                float centered_sample = (float)rx_buf[i] - 127.0f;
                windowed_data[i] = centered_sample * hann_window[i];
            }

            /* 2. Run Goertzel on the targeted frequencies */
            float mag_50hz = goertzel_mag(windowed_data, PAYLOAD_SIZE, 50.0f, SAMPLE_RATE);
            
            /* Assuming 75Hz is the calculated slip-dependent fault frequency */
            float mag_75hz = goertzel_mag(windowed_data, PAYLOAD_SIZE, 75.0f, SAMPLE_RATE); 

            /* 3. Calculate Relative dB (The load-agnostic AI Metric) */
            float db_ratio = -100.0f; /* Default safe value */
            if (mag_50hz > 0.01f && mag_75hz > 0.001f) {
                db_ratio = 20.0f * log10f(mag_75hz / mag_50hz);
            }

            /* 4. Output the results to the terminal */
            printk("FUNDAMENTAL: %.2f | FAULT: %.2f | SEVERITY: %.2f dB\n", mag_50hz, mag_75hz, db_ratio);

            /* 5. Send acknowledgment back to Simulink (\r\n terminator included) */
            char ack_msg[32] = "DSP Processed Data\r\n";
            for (int i = 0; i < strlen(ack_msg); i++) {
                uart_poll_out(dev, ack_msg[i]);
            }

            /* Empty the bucket for the next batch */
            rx_ptr = 0;
        }
    }
}

int main(void)
{
    /* Pre-compute the math before starting the hardware listeners */
    init_hann_window();

    if (!device_is_ready(uart_dev)) return 0;
    uart_irq_callback_set(uart_dev, uart_cb);
    uart_irq_rx_enable(uart_dev);
    
    printk("LPC55S69 Startup MVP Pipeline Booted.\n");
    printk("Hann Window Pre-Computed. Waiting for Simulink Data...\n");
    
    /* Put the Cortex-M33 to sleep and let the interrupts do the heavy lifting */
    while (1) { 
        k_sleep(K_MSEC(1000)); 
    }
    return 0;
}
