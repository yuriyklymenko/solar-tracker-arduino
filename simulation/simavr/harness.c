// simavr test bench for solar_tracker firmware
// - drives ADC inputs A0/A1/A2 from a scenario file
// - emulates PCF8574 (0x27) + HD44780 in 4-bit mode, decodes LCD text
// - measures servo pulse width on PB1 (D9)
// - captures UART output
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "sim_avr.h"
#include "sim_elf.h"
#include "avr_adc.h"
#include "avr_twi.h"
#include "avr_ioport.h"
#include "avr_uart.h"
#include "sim_irq.h"

static avr_t *avr;
static avr_irq_t *twi_in;
// LCD model
static char ddram[128];
static int lcd_addr = 0, mode4 = 0, have_hi = 0, hi_nib = 0;
static uint8_t last_pcf = 0;
static void lcd_byte(int rs, uint8_t b) {
    if (!rs) {
        if (b == 0x01) { memset(ddram, ' ', sizeof ddram); lcd_addr = 0; }
        else if (b == 0x02 || b == 0x03) lcd_addr = 0;
        else if (b & 0x80) lcd_addr = b & 0x7f;
    } else { ddram[lcd_addr & 0x7f] = b; lcd_addr++; }
}
static void pcf_write(uint8_t v) {
    // P0=RS P1=RW P2=EN P3=BL P4..7=D4..D7 ; latch on EN falling edge
    if ((last_pcf & 0x04) && !(v & 0x04)) {
        int nib = (last_pcf >> 4) & 0x0f, rs = last_pcf & 1;
        if (!mode4) {
            uint8_t b = nib << 4;
            if ((b & 0xF0) == 0x20) mode4 = 1; // function set 4-bit
            else if (b != 0x30) lcd_byte(rs, b);
            have_hi = 0;
        } else {
            if (!have_hi) { hi_nib = nib; have_hi = 1; }
            else { lcd_byte(rs, (hi_nib << 4) | nib); have_hi = 0; }
        }
    }
    last_pcf = v;
}
static int twi_sel = 0;
static void twi_out_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    avr_twi_msg_irq_t v; v.u.v = value;
    if (v.u.twi.msg & TWI_COND_STOP) twi_sel = 0;
    if (v.u.twi.msg & TWI_COND_START) {
        twi_sel = ((v.u.twi.addr >> 1) == 0x27);
        if (twi_sel) avr_raise_irq(twi_in, avr_twi_irq_msg(TWI_COND_ACK, v.u.twi.addr, 1));
    }
    if (twi_sel && (v.u.twi.msg & TWI_COND_WRITE)) {
        avr_raise_irq(twi_in, avr_twi_irq_msg(TWI_COND_ACK, v.u.twi.addr, 1));
        pcf_write(v.u.twi.data);
    }
}
// servo
static avr_cycle_count_t rise = 0; static double pulse_us = 0;
static void servo_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    if (value) rise = avr->cycle;
    else if (rise) pulse_us = (avr->cycle - rise) / 16.0;
}
// uart
static char uline[256]; static int ulen = 0; static FILE *uartf;
static void uart_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    char c = value;
    if (c == '\n') { uline[ulen] = 0; fprintf(uartf, "%.3f;%s\n", avr->cycle / 16e6, uline); ulen = 0; }
    else if (c != '\r' && ulen < 255) uline[ulen++] = c;
}
// ADC inputs (mV)
static int mv[3] = {2500, 2500, 0};
static void adc_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
    // before each conversion, re-apply current input voltages
    for (int i = 0; i < 3; i++)
        avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC0 + i), mv[i]);
}
// Servo library: 544us = 0 deg, 2400us = 180 deg
static double angle_from_pulse(double us) { return (us - 544.0) * 180.0 / (2400.0 - 544.0); }

int main(int argc, char **argv) {
    elf_firmware_t f; memset(&f, 0, sizeof f);
    elf_read_firmware(argv[1], &f);
    strcpy(f.mmcu, "atmega328p"); f.frequency = 16000000;
    avr = avr_make_mcu_by_name(f.mmcu); avr_init(avr); avr_load_firmware(avr, &f);
    avr->vcc = avr->avcc = avr->aref = 5000;
    memset(ddram, ' ', sizeof ddram);
    twi_in = avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_INPUT);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_OUTPUT), twi_out_hook, NULL);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 1), servo_hook, NULL);
    uint32_t fl = 0; avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &fl); fl &= ~AVR_UART_FLAG_STDIO; avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &fl);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), uart_hook, NULL);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_OUT_TRIGGER), adc_hook, NULL);
    uartf = fopen(argv[3], "w");
    FILE *sc = fopen(argv[2], "r"); FILE *tr = fopen(argv[4], "w");
    // scenario lines: t_end_s mv0 mv1 mv2 label
    double tend; int a, b, c; char label[64]; double next_sample = 0;
    while (fscanf(sc, "%lf %d %d %d %63s", &tend, &a, &b, &c, label) == 5) {
        mv[0] = a; mv[1] = b; mv[2] = c;
        while (avr->cycle / 16e6 < tend) {
            int st = avr_run(avr);
            if (st == cpu_Done || st == cpu_Crashed) { fprintf(stderr, "cpu stopped %d\n", st); return 1; }
            double t = avr->cycle / 16e6;
            if (t >= next_sample) { fprintf(tr, "%.2f;%.1f;%s\n", t, angle_from_pulse(pulse_us), label); next_sample += 0.1; }
        }
        printf("SNAP %s t=%.1f pulse=%.0fus angle=%.1f | %.16s | %.16s\n", label, tend, pulse_us, angle_from_pulse(pulse_us), ddram, ddram + 0x40);
        fflush(stdout);
    }
    fclose(uartf); fclose(tr);
    return 0;
}
