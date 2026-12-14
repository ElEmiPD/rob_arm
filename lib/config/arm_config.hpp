#ifndef ARM_CONFIG_HPP
#define ARM_CONFIG_HPP

// Definiciones compartidas por todos los módulos del brazo

#define VERSION 2

#define NUM_SERVOS 6

// Definición de pines
typedef enum {
    pinSM1 = 19,    // Base
    pinSM2 = 23,    // Hombro
    pinSM3 = 18,    // Codo
    pinSM4 = 17,    // Muñeca
    pinSM5 = 16,    // Giro
    pinSM6 = 14     // Pinza
} Servos_t;

/*
  Nombre del comando y rango de cada servo (indice 0 = servo 1).
  Comando: <nombre><angulo>  ->  base50, codo60, pinza120 ...
  Cambia los nombres en arm_config.cpp si tu brazo usa otros.
*/
struct ServoConfig {
    const char *name;
    int minAngle;
    int maxAngle;
};

extern const ServoConfig servoCfg[NUM_SERVOS];

static const int POS_INICIAL = 90;

#endif // ARM_CONFIG_HPP
