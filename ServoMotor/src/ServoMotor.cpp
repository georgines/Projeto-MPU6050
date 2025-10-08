#include "ServoMotor.h"

#include <cmath>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

namespace
{
    constexpr double CONTAGEM_TOTAL_MAXIMA_PWM = 65536.0;
    constexpr double VALOR_MAXIMO_WRAP_PWM = 65535.0;
    constexpr double DIVISOR_MINIMO_PERMITIDO = 1.0;
    constexpr double DIVISOR_MAXIMO_PERMITIDO = 255.0;
    constexpr double VALOR_MINIMO_WRAP_PWM = 1.0;
    constexpr double MICROSEGUNDOS_POR_SEGUNDO = 1'000'000.0;
}

ServoMotor::ServoMotor(uint pino_pwm,
                       uint32_t pulso_minimo_us,
                       uint32_t pulso_maximo_us,
                       float frequencia_pwm_hz)
    : pinoPwm(pino_pwm),
      slicePwm(0u),
      canalPwm(0u),
      pulsoMinimoUs(pulso_minimo_us),
      pulsoMaximoUs(pulso_maximo_us),
      anguloAtual(static_cast<float>(ANGULO_MINIMO_GRAUS)),
      servoInicializado(false),
      frequenciaPwmHz(frequencia_pwm_hz),
      periodoPwmUs(0.0f),
      divisorClockPwm(0.0f),
      valorWrapPwm(0u)
{
}

bool ServoMotor::inicializarServo()
{
    if (servoInicializado) {
        return true;
    }

    if (pulsoMinimoUs >= pulsoMaximoUs) {
        return false;
    }

    if (frequenciaPwmHz <= 0.0f) {
        frequenciaPwmHz = FREQUENCIA_PWM_PADRAO_HZ;
    }

    if (!calcularParametrosPwm(frequenciaPwmHz)) {
        return false;
    }

    if (static_cast<float>(pulsoMaximoUs) >= periodoPwmUs) {
        return false;
    }

    if (!configurarHardwarePwm()) {
        return false;
    }

    servoInicializado = true;

    if (!definirAngulo(static_cast<float>(ANGULO_MINIMO_GRAUS))) {
        servoInicializado = false;
        pwm_set_enabled(slicePwm, false);
        return false;
    }

    return true;
}

bool ServoMotor::definirAngulo(float angulo_graus)
{
    if (!servoInicializado) {
        return false;
    }

    if (angulo_graus < static_cast<float>(ANGULO_MINIMO_GRAUS)) {
        angulo_graus = static_cast<float>(ANGULO_MINIMO_GRAUS);
    }

    if (angulo_graus > static_cast<float>(ANGULO_MAXIMO_GRAUS)) {
        angulo_graus = static_cast<float>(ANGULO_MAXIMO_GRAUS);
    }

    const float intervalo_angulo = static_cast<float>(ANGULO_MAXIMO_GRAUS - ANGULO_MINIMO_GRAUS);

    if (intervalo_angulo <= 0.0f) {
        return false;
    }

    const float proporcao = (angulo_graus - static_cast<float>(ANGULO_MINIMO_GRAUS)) / intervalo_angulo;

    const float faixa_pulso = static_cast<float>(pulsoMaximoUs - pulsoMinimoUs);

    const float pulso_desejado_float = static_cast<float>(pulsoMinimoUs) + (faixa_pulso * proporcao);
    const uint32_t pulso_desejado_us = static_cast<uint32_t>(std::round(pulso_desejado_float));

    if (!definirPulsoMicrosegundos(pulso_desejado_us)) {
        return false;
    }

    anguloAtual = angulo_graus;

    return true;
}

bool ServoMotor::definirPulsoMicrosegundos(uint32_t pulso_us)
{
    if (!servoInicializado) {
        return false;
    }

    if (pulso_us < pulsoMinimoUs) {
        pulso_us = pulsoMinimoUs;
    }

    if (pulso_us > pulsoMaximoUs) {
        pulso_us = pulsoMaximoUs;
    }

    if (!atualizarNivelPwm(pulso_us)) {
        return false;
    }

    const float intervalo_pulso = static_cast<float>(pulsoMaximoUs - pulsoMinimoUs);

    if (intervalo_pulso <= 0.0f) {
        return false;
    }

    const float proporcao = static_cast<float>(pulso_us - pulsoMinimoUs) / intervalo_pulso;
    const float intervalo_angulo = static_cast<float>(ANGULO_MAXIMO_GRAUS - ANGULO_MINIMO_GRAUS);

    anguloAtual = static_cast<float>(ANGULO_MINIMO_GRAUS) + (proporcao * intervalo_angulo);

    return true;
}

bool ServoMotor::configurarFaixaPulsoMicrosegundos(uint32_t pulso_minimo_us,
                                                    uint32_t pulso_maximo_us)
{
    if (pulso_minimo_us >= pulso_maximo_us) {
        return false;
    }

    pulsoMinimoUs = pulso_minimo_us;
    pulsoMaximoUs = pulso_maximo_us;

    if (!servoInicializado) {
        return true;
    }

    if (periodoPwmUs <= 0.0f) {
        return false;
    }

    if (static_cast<float>(pulso_maximo_us) >= periodoPwmUs) {
        return false;
    }

    return definirAngulo(anguloAtual);
}

float ServoMotor::obterAnguloAtual() const
{
    return anguloAtual;
}

bool ServoMotor::calcularParametrosPwm(float frequencia_desejada_hz)
{
    const uint32_t frequencia_clock_hz = clock_get_hz(clk_sys);

    if (frequencia_clock_hz == 0u) {
        return false;
    }

    if (frequencia_desejada_hz <= 0.0f) {
        return false;
    }

    const double frequencia_clock = static_cast<double>(frequencia_clock_hz);
    const double frequencia_desejada = static_cast<double>(frequencia_desejada_hz);

    double divisor_minimo = std::ceil(frequencia_clock / (frequencia_desejada * CONTAGEM_TOTAL_MAXIMA_PWM));

    if (divisor_minimo < DIVISOR_MINIMO_PERMITIDO) {
        divisor_minimo = DIVISOR_MINIMO_PERMITIDO;
    }

    if (divisor_minimo > DIVISOR_MAXIMO_PERMITIDO) {
        divisor_minimo = DIVISOR_MAXIMO_PERMITIDO;
    }

    double valor_wrap_calculado = std::floor(frequencia_clock / (frequencia_desejada * divisor_minimo)) - 1.0;

    if (valor_wrap_calculado < VALOR_MINIMO_WRAP_PWM) {
        valor_wrap_calculado = VALOR_MINIMO_WRAP_PWM;
    }

    if (valor_wrap_calculado > VALOR_MAXIMO_WRAP_PWM) {
        valor_wrap_calculado = VALOR_MAXIMO_WRAP_PWM;
    }

    divisorClockPwm = static_cast<float>(divisor_minimo);
    valorWrapPwm = static_cast<uint16_t>(valor_wrap_calculado);

    const double frequencia_real = frequencia_clock /
                                   (divisor_minimo * static_cast<double>(valorWrapPwm + 1u));

    if (frequencia_real <= 0.0) {
        return false;
    }

    periodoPwmUs = static_cast<float>(MICROSEGUNDOS_POR_SEGUNDO / frequencia_real);
    frequenciaPwmHz = static_cast<float>(frequencia_real);

    return true;
}

bool ServoMotor::configurarHardwarePwm()
{
    gpio_set_function(pinoPwm, GPIO_FUNC_PWM);

    slicePwm = pwm_gpio_to_slice_num(pinoPwm);
    canalPwm = pwm_gpio_to_channel(pinoPwm);

    pwm_config configuracao_pwm = pwm_get_default_config();
    pwm_config_set_clkdiv(&configuracao_pwm, divisorClockPwm);
    pwm_config_set_wrap(&configuracao_pwm, valorWrapPwm);

    pwm_init(slicePwm, &configuracao_pwm, true);

    return true;
}

bool ServoMotor::converterPulsoParaNivel(uint32_t pulso_us, uint16_t &nivel_pwm) const
{
    if (periodoPwmUs <= 0.0f) {
        return false;
    }

    const float pulso_us_float = static_cast<float>(pulso_us);
    const float proporcao_pulso = pulso_us_float / periodoPwmUs;
    const float nivel_calculado = proporcao_pulso * static_cast<float>(valorWrapPwm + 1u);

    float nivel_limitado = nivel_calculado;

    if (nivel_limitado < 0.0f) {
        nivel_limitado = 0.0f;
    }

    const float nivel_maximo = static_cast<float>(valorWrapPwm);

    if (nivel_limitado > nivel_maximo) {
        nivel_limitado = nivel_maximo;
    }

    nivel_pwm = static_cast<uint16_t>(std::round(nivel_limitado));

    if (nivel_pwm > valorWrapPwm) {
        nivel_pwm = valorWrapPwm;
    }

    return true;
}

bool ServoMotor::atualizarNivelPwm(uint32_t pulso_us)
{
    if (!servoInicializado) {
        return false;
    }

    uint16_t nivel_pwm = 0u;

    if (!converterPulsoParaNivel(pulso_us, nivel_pwm)) {
        return false;
    }

    pwm_set_chan_level(slicePwm, canalPwm, nivel_pwm);

    return true;
}
