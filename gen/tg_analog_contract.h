/* GFSK GPIO contract constants for DJI Goggles 3 (zv902), sourced from tinkerglass-mod-analog. */
#ifndef TG_ANALOG_CONTRACT_H
#define TG_ANALOG_CONTRACT_H

#define TG_GFSK_RESET     "/sys/class/gpio/gpio56/value"
#define TG_GFSK_AMPLIFIER "/sys/class/gpio/gpio91/value"
#define TG_GFSK_SYNC      "/sys/class/gpio/gpio83/value"
#define TG_GFSK_UP_MS     60000

#endif /* TG_ANALOG_CONTRACT_H */
