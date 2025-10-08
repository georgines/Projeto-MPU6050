#include <cstdio>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <cstdarg>
#include <cstddef>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/i2c.h"

#include "PortaSerial.h"
#include "Mpu6050.h"
#include "ServoMotor.h"
#include "u8g2pico.h"

#define UART_ID uart1
#define UART_TAXA 115200u
#define UART_PINO_TX 8u
#define UART_PINO_RX 9u

#define I2C_EM_USO i2c0
#define I2C_PINO_SDA 0u
#define I2C_PINO_SCL 1u
#define I2C_FREQUENCIA_HZ 100000u
#define I2C_MPU_ADDR 0x68

#define DLPF_CFG 3u
#define SMPLRT_DIV_CFG 9u
#define FAIXA_ACCEL_CFG Mpu6050::FaixaAcelerometro::G2
#define FAIXA_GIRO_CFG Mpu6050::FaixaGiroscopio::DPS250
#define GANHO_COMPLEMENTAR 0.98f

#define LIMIAR_ALERTA_GRAUS 60.0f
#define SERVO_PINO 4u
#define SERVO_ANG_MIN 0
#define SERVO_ANG_MAX 180
#define ATRASO_LOOP_MS 20

#define I2C_PORT i2c1
#define SDA_PIN 14u
#define SCL_PIN 15u
#define I2C_ADDR 0x3C

#define TAMANHO_BUFFER_LOG 256U

u8g2pico_t displayU8g2;
PortaSerial portaSerial(UART_ID, UART_TAXA, UART_PINO_TX, UART_PINO_RX);
Mpu6050 sensorImu(I2C_EM_USO, I2C_PINO_SDA, I2C_PINO_SCL, I2C_FREQUENCIA_HZ, I2C_MPU_ADDR);
ServoMotor servoMotor(SERVO_PINO);

static void enviarLog(const char* formato, ...)
{
    char buffer[TAMANHO_BUFFER_LOG] = {0};

    va_list lista_argumentos;
    va_start(lista_argumentos, formato);
    int quantidade_formatada = std::vsnprintf(buffer, TAMANHO_BUFFER_LOG, formato, lista_argumentos);
    va_end(lista_argumentos);

    if (quantidade_formatada <= 0) {
        return;
    }

    std::size_t comprimento_util = static_cast<std::size_t>(quantidade_formatada);

    if (comprimento_util >= TAMANHO_BUFFER_LOG) {
        comprimento_util = TAMANHO_BUFFER_LOG - 1U;
    }

    bool possui_quebra_linha = (comprimento_util > 0U && buffer[comprimento_util - 1U] == '\n');

    if (possui_quebra_linha) {
        buffer[comprimento_util - 1U] = '\0';
    }

    portaSerial.enviarTexto(buffer);

    if (possui_quebra_linha) {
        portaSerial.enviarTexto(PortaSerial::FIM_LINHA);
    }
}

static void inicializarDisplayLcd()
{
    u8g2_Setup_ssd1306_i2c_128x64_noname_f_pico(&displayU8g2, I2C_PORT, SDA_PIN, SCL_PIN, U8G2_R0, I2C_ADDR);
    u8g2_InitDisplay(&displayU8g2);
    u8g2_SetPowerSave(&displayU8g2, 0);
    u8g2_ClearBuffer(&displayU8g2);
    u8g2_SendBuffer(&displayU8g2);
}

static void atualizarDisplayComOrientacoes(float roll_graus, float pitch_graus, unsigned angulo_servo)
{
    static char ultimo_texto_roll[64];
    static char ultimo_texto_pitch[64];
    static char ultimo_texto_servo[32];
    static bool display_inicializado;

    char texto_roll[64];
    char texto_pitch[64];
    char texto_servo[32];
    char texto_alerta[32];

    std::snprintf(texto_roll, sizeof(texto_roll), "ROLL:%5.1f", roll_graus);
    std::snprintf(texto_pitch, sizeof(texto_pitch), "PITCH:%5.1f", pitch_graus);
    std::snprintf(texto_servo, sizeof(texto_servo), "SERVO:%3u", angulo_servo);
    std::snprintf(texto_alerta, sizeof(texto_alerta), "%s", (std::fabs(pitch_graus) > LIMIAR_ALERTA_GRAUS ? "!!ALERTA!!" : ""));

    bool texto_roll_mudou = std::strcmp(texto_roll, ultimo_texto_roll) != 0;
    bool texto_pitch_mudou = std::strcmp(texto_pitch, ultimo_texto_pitch) != 0;
    bool texto_servo_mudou = std::strcmp(texto_servo, ultimo_texto_servo) != 0;
    bool precisa_atualizar = (texto_roll_mudou || texto_pitch_mudou || texto_servo_mudou) || !display_inicializado;

    if (precisa_atualizar)
    {
        u8g2_ClearBuffer(&displayU8g2);
        u8g2_SetFont(&displayU8g2, u8g2_font_ncenB08_tr);
        u8g2_DrawStr(&displayU8g2, 0, 15, texto_roll);
        u8g2_DrawStr(&displayU8g2, 0, 30, texto_pitch);
        u8g2_DrawStr(&displayU8g2, 0, 45, texto_servo);
        u8g2_DrawStr(&displayU8g2, 0, 60, texto_alerta);
        u8g2_SendBuffer(&displayU8g2);

        std::strncpy(ultimo_texto_roll, texto_roll, sizeof(ultimo_texto_roll));
        std::strncpy(ultimo_texto_pitch, texto_pitch, sizeof(ultimo_texto_pitch));
        std::strncpy(ultimo_texto_servo, texto_servo, sizeof(ultimo_texto_servo));
        display_inicializado = true;
    }
}

static inline unsigned calcularAnguloServoPeloPitch(float pitch_graus)
{
    float pitch_limitado = std::clamp(pitch_graus, -90.0f, 90.0f);
    float proporcao = (pitch_limitado + 90.0f) / 180.0f;
    int angulo_calculado = (int)(proporcao * (SERVO_ANG_MAX - SERVO_ANG_MIN)) + SERVO_ANG_MIN;
    angulo_calculado = std::clamp(angulo_calculado, SERVO_ANG_MIN, SERVO_ANG_MAX);
    return (unsigned)angulo_calculado;
}

int main()
{
    portaSerial.iniciar();
    enviarLog("Inicializando...\n");

    sensorImu.definirFaixaAcelerometro(FAIXA_ACCEL_CFG);
    sensorImu.definirFaixaGiroscopio(FAIXA_GIRO_CFG);
    sensorImu.definirDlpf(DLPF_CFG);
    sensorImu.definirDivisorTaxaAmostragem(SMPLRT_DIV_CFG);
    sensorImu.definirGanhoComplementar(GANHO_COMPLEMENTAR);

    if (!sensorImu.iniciarSensor())
    {
        enviarLog("[ERRO] iniciarSensor() falhou mesmo com WHO_AM_I ok.\n");
        enviarLog("      Tente reduzir a 50~100 kHz ou trocar pinos para GP4/GP5.\n");
        while (true)
        {
            sleep_ms(1000);
        }
    }
    enviarLog("[OK] iniciarSensor() ok.\n");

    enviarLog("Calibrando giroscopio (parado)...\n");
    bool calibrado = sensorImu.calibrarGiroscopio(400, 2);
    if (!calibrado)
        enviarLog("[AVISO] Calibracao falhou; seguindo sem offset.\n");
    if (calibrado)
    {
        auto offsets = sensorImu.obterOffsetsGiroscopio();
        enviarLog("Offsets: X=%.3f Y=%.3f Z=%.3f (°/s)\n", offsets.x, offsets.y, offsets.z);
    }

    servoMotor.inicializarServo();
    inicializarDisplayLcd();

    while (true)
    {
        auto amostras = sensorImu.atualizar();
        auto orientacao = sensorImu.obterOrientacaoFiltrada();

        unsigned angulo_servo = calcularAnguloServoPeloPitch(orientacao.pitch);
        servoMotor.definirAngulo(static_cast<float>(angulo_servo));

        enviarLog("AXg:%6.3f AYg:%6.3f AZg:%6.3f | GX:%7.3f GY:%7.3f GZ:%7.3f | "
                  "Pitch:%7.2f Roll:%7.2f | T:%5.2f C | Servo:%3u%s\n",
                  amostras.axG, amostras.ayG, amostras.azG, amostras.gxDps, amostras.gyDps, amostras.gzDps,
                  orientacao.pitch, orientacao.roll, amostras.tempC, angulo_servo,
                  (std::fabs(orientacao.pitch) > LIMIAR_ALERTA_GRAUS ? "  <ALERTA>" : ""));

        atualizarDisplayComOrientacoes(orientacao.roll, orientacao.pitch, angulo_servo);

        sleep_ms(ATRASO_LOOP_MS);
    }
}
