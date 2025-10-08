#ifndef SERVOMOTOR_H
#define SERVOMOTOR_H

#include <cstdint>
#include "pico/types.h"

class ServoMotor {
public:
    static constexpr float FREQUENCIA_PWM_PADRAO_HZ = 50.0f;
    static constexpr uint16_t ANGULO_MINIMO_GRAUS = 0u;
    static constexpr uint16_t ANGULO_MAXIMO_GRAUS = 180u;
    static constexpr uint32_t PULSO_MINIMO_US = 1000u;
    static constexpr uint32_t PULSO_MAXIMO_US = 2000u;

    ServoMotor(uint pino_pwm,
               uint32_t pulso_minimo_us = PULSO_MINIMO_US,
               uint32_t pulso_maximo_us = PULSO_MAXIMO_US,
               float frequencia_pwm_hz = FREQUENCIA_PWM_PADRAO_HZ);

    bool inicializarServo();

    bool definirAngulo(float angulo_graus);

    bool definirPulsoMicrosegundos(uint32_t pulso_us);

    bool configurarFaixaPulsoMicrosegundos(uint32_t pulso_minimo_us,
                                           uint32_t pulso_maximo_us);

    float obterAnguloAtual() const;

private:
    bool calcularParametrosPwm(float frequencia_desejada_hz);

    bool configurarHardwarePwm();

    bool converterPulsoParaNivel(uint32_t pulso_us, uint16_t &nivel_pwm) const;

    bool atualizarNivelPwm(uint32_t pulso_us);

    uint pinoPwm;
    uint slicePwm;
    uint canalPwm;
    uint32_t pulsoMinimoUs;
    uint32_t pulsoMaximoUs;
    float anguloAtual;
    bool servoInicializado;
    float frequenciaPwmHz;
    float periodoPwmUs;
    float divisorClockPwm;
    uint16_t valorWrapPwm;
};

#endif
