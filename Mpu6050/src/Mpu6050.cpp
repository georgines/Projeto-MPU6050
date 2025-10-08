#include "mpu6050.h"

#include "pico/stdlib.h"
#include "pico/time.h"

static inline bool whoAmIValido(uint8_t who) {
    return (who == 0x68
         || who == 0x69
         || who == 0x70
         || who == 0x71
         || who == 0x73
    );
}

Mpu6050::Mpu6050(i2c_inst_t* i2c,
                 uint8_t pinoSda,
                 uint8_t pinoScl,
                 uint32_t frequenciaI2cHz,
                 uint8_t endereco)
: i2cInst(i2c),
  sdaPino(pinoSda),
  sclPino(pinoScl),
  i2cFrequenciaHz(frequenciaI2cHz),
  endereco(endereco),
  faixaAcelerometro(FaixaAcelerometro::G2),
  faixaGiroscopio(FaixaGiroscopio::DPS250),
  dlpfConfig(3),
  divisorTaxaAmostragem(9),
  ganhoComplementar(0.98f) {}

bool Mpu6050::escreverRegistrador(uint8_t reg, uint8_t dado) const {
    uint8_t buffer[2] = { reg, dado };
    int escrito = i2c_write_blocking(i2cInst, endereco, buffer, 2, false);
    return (escrito == 2);
}
bool Mpu6050::lerRegistradores(uint8_t reg_inicio, uint8_t* buf, int len) const {
    int ok = i2c_write_blocking(i2cInst, endereco, &reg_inicio, 1, true);
    if (ok != 1) return false;
    int lido = i2c_read_blocking(i2cInst, endereco, buf, len, false);
    return (lido == len);
}

float Mpu6050::lsbPorG() const {
    switch (faixaAcelerometro) {
        default:
        case FaixaAcelerometro::G2:  return 16384.0f;
        case FaixaAcelerometro::G4:  return 8192.0f;
        case FaixaAcelerometro::G8:  return 4096.0f;
        case FaixaAcelerometro::G16: return 2048.0f;
    }
}
float Mpu6050::lsbPorDps() const {
    switch (faixaGiroscopio) {
        default:
        case FaixaGiroscopio::DPS250:  return 131.0f;
        case FaixaGiroscopio::DPS500:  return 65.5f;
        case FaixaGiroscopio::DPS1000: return 32.8f;
        case FaixaGiroscopio::DPS2000: return 16.4f;
    }
}

void Mpu6050::calcularAngulosAcelerometro(const DadosConvertidos& s, Orientacao& out) const {
    float pitch_calc = std::atan2(-s.axG, std::sqrt(s.ayG * s.ayG + s.azG * s.azG)) * (180.0f / pi);
    float roll_calc  = std::atan2( s.ayG, s.azG)                                     * (180.0f / pi);
    out.pitch = pitch_calc;
    out.roll  = roll_calc;
}

bool Mpu6050::iniciarSensor() {
    i2c_init(i2cInst, i2cFrequenciaHz);
    gpio_set_function(sdaPino, GPIO_FUNC_I2C);
    gpio_set_function(sclPino, GPIO_FUNC_I2C);
    gpio_pull_up(sdaPino);
    gpio_pull_up(sclPino);
    sleep_ms(50);

    if (!escreverRegistrador(regPwrMgmt1, 0x01)) return false;
    sleep_ms(50);

    if (!escreverRegistrador(regSignalReset, 0x07)) return false;
    sleep_ms(50);

    if (!aplicarConfiguracao()) return false;

    uint8_t who = 0;
    if (!lerRegistradores(regWhoAmI, &who, 1)) return false;
    if (!whoAmIValido(who)) return false;

    ultimoUs = to_us_since_boot(get_absolute_time());
    return true;
}

Mpu6050& Mpu6050::definirFaixaAcelerometro(FaixaAcelerometro faixa) { faixaAcelerometro = faixa; return *this; }
Mpu6050& Mpu6050::definirFaixaGiroscopio (FaixaGiroscopio faixa)     { faixaGiroscopio  = faixa; return *this; }
Mpu6050& Mpu6050::definirDlpf(uint8_t cfg_0_a_6)                      { dlpfConfig       = (cfg_0_a_6 & 0x07); return *this; }
Mpu6050& Mpu6050::definirDivisorTaxaAmostragem(uint8_t div)           { divisorTaxaAmostragem = div; return *this; }
Mpu6050& Mpu6050::definirGanhoComplementar(float a) {
    if (a < 0.0f) a = 0.0f;
    if (a > 1.0f) a = 1.0f;
    ganhoComplementar = a;
    return *this;
}

bool Mpu6050::aplicarConfiguracao() {
    uint8_t atual = 0;

    if (!lerRegistradores(regConfig, &atual, 1)) return false;
    uint8_t novo_cfg = static_cast<uint8_t>((atual & ~uint8_t(0x07)) | dlpfConfig);
    if (!escreverRegistrador(regConfig, novo_cfg)) return false;

    if (!escreverRegistrador(regDivTaxaAmostragem, divisorTaxaAmostragem)) return false;

    if (!lerRegistradores(regConfigGiro, &atual, 1)) return false;
    uint8_t gyro_bits = static_cast<uint8_t>((static_cast<uint8_t>(faixaGiroscopio) & 0x03u) << 3);
    uint8_t novo_gyro = static_cast<uint8_t>((atual & ~uint8_t(0x18)) | gyro_bits);
    if (!escreverRegistrador(regConfigGiro, novo_gyro)) return false;

    if (!lerRegistradores(regConfigAccel, &atual, 1)) return false;
    uint8_t accel_bits = static_cast<uint8_t>((static_cast<uint8_t>(faixaAcelerometro) & 0x03u) << 3);
    uint8_t novo_accel = static_cast<uint8_t>((atual & ~uint8_t(0x18)) | accel_bits);
    if (!escreverRegistrador(regConfigAccel, novo_accel)) return false;

    return true;
}

bool Mpu6050::calibrarGiroscopio(uint16_t amostras, uint16_t atraso_ms) {
    double soma_x = 0.0, soma_y = 0.0, soma_z = 0.0;
    float  lsb_por_dps = lsbPorDps();

    for (uint16_t i = 0; i < amostras; ++i) {
        uint8_t buf[6] = {0};
        if (!lerRegistradores(regGiroXoutH, buf, 6)) return false;

        int16_t gx = (int16_t)((buf[0] << 8) | buf[1]);
        int16_t gy = (int16_t)((buf[2] << 8) | buf[3]);
        int16_t gz = (int16_t)((buf[4] << 8) | buf[5]);

        soma_x += static_cast<float>(gx) / lsb_por_dps;
        soma_y += static_cast<float>(gy) / lsb_por_dps;
        soma_z += static_cast<float>(gz) / lsb_por_dps;

        sleep_ms(atraso_ms);
    }

    offsetsGiroscopio.x = static_cast<float>(soma_x / amostras);
    offsetsGiroscopio.y = static_cast<float>(soma_y / amostras);
    offsetsGiroscopio.z = static_cast<float>(soma_z / amostras);
    return true;
}

Mpu6050::OffsetsGiroscopio Mpu6050::obterOffsetsGiroscopio() const { return offsetsGiroscopio; }

Mpu6050::DadosBrutos Mpu6050::lerBruto() {
    DadosBrutos r { false, 0,0,0, 0,0,0, 0 };

    uint8_t buf_acc[6] = {0};
    uint8_t buf_tmp[2] = {0};
    uint8_t buf_gyr[6] = {0};

    bool ok_acc = lerRegistradores(regAccelXoutH, buf_acc, 6);
    bool ok_tmp = lerRegistradores(regTempOutH,   buf_tmp, 2);
    bool ok_gyr = lerRegistradores(regGiroXoutH,  buf_gyr, 6);
    if (!(ok_acc && ok_tmp && ok_gyr)) return r;

    r.ax = (int16_t)((buf_acc[0] << 8) | buf_acc[1]);
    r.ay = (int16_t)((buf_acc[2] << 8) | buf_acc[3]);
    r.az = (int16_t)((buf_acc[4] << 8) | buf_acc[5]);

    r.tempRaw = (int16_t)((buf_tmp[0] << 8) | buf_tmp[1]);

    r.gx = (int16_t)((buf_gyr[0] << 8) | buf_gyr[1]);
    r.gy = (int16_t)((buf_gyr[2] << 8) | buf_gyr[3]);
    r.gz = (int16_t)((buf_gyr[4] << 8) | buf_gyr[5]);

    r.ok = true;
    return r;
}

Mpu6050::DadosConvertidos Mpu6050::lerConvertido() {
    DadosConvertidos s { false, 0,0,0, 0,0,0, 0 };
    DadosBrutos r = lerBruto();
    if (!r.ok) return s;

    float lsb_g   = lsbPorG();
    float lsb_dps = lsbPorDps();

    s.axG = static_cast<float>(r.ax) / lsb_g;
    s.ayG = static_cast<float>(r.ay) / lsb_g;
    s.azG = static_cast<float>(r.az) / lsb_g;

    s.gxDps = static_cast<float>(r.gx) / lsb_dps - offsetsGiroscopio.x;
    s.gyDps = static_cast<float>(r.gy) / lsb_dps - offsetsGiroscopio.y;
    s.gzDps = static_cast<float>(r.gz) / lsb_dps - offsetsGiroscopio.z;

    s.tempC = (static_cast<float>(r.tempRaw) / 340.0f) + 36.53f;

    s.ok = true;
    return s;
}

Mpu6050::DadosConvertidos Mpu6050::atualizar() {
    uint64_t agora_us = to_us_since_boot(get_absolute_time());
    float dt_s = (ultimoUs == 0) ? 0.01f : (float)(agora_us - ultimoUs) / 1'000'000.0f;
    ultimoUs = agora_us;

    ultimaConversao = lerConvertido();
    if (!ultimaConversao.ok) return ultimaConversao;

    Orientacao ori_acc{};
    calcularAngulosAcelerometro(ultimaConversao, ori_acc);

    float roll_integrado  = orientacaoFiltrada.roll  + ultimaConversao.gxDps * dt_s;
    float pitch_integrado = orientacaoFiltrada.pitch + ultimaConversao.gyDps * dt_s;

    float proximidade = std::fabs(ori_acc.pitch) / 90.0f;
    if (proximidade < 0.0f) proximidade = 0.0f;
    if (proximidade > 1.0f) proximidade = 1.0f;

    float alpha = ganhoComplementar + (1.0f - ganhoComplementar) * proximidade;

    float norma_acc = std::sqrt(ultimaConversao.axG * ultimaConversao.axG + ultimaConversao.ayG * ultimaConversao.ayG + ultimaConversao.azG * ultimaConversao.azG);
    float desvio = std::fabs(norma_acc - 1.0f);
    float coef = desvio / 0.3f;
    if (coef < 0.0f) coef = 0.0f;
    if (coef > 1.0f) coef = 1.0f;
    alpha = alpha + (1.0f - alpha) * coef;

    float novo_roll = alpha * roll_integrado + (1.0f - alpha) * ori_acc.roll;
    float novo_pitch = alpha * pitch_integrado + (1.0f - alpha) * ori_acc.pitch;

    float diff_roll = novo_roll - orientacaoFiltrada.roll;
    if (diff_roll > 180.0f) novo_roll = novo_roll - 360.0f;
    if (diff_roll < -180.0f) novo_roll = novo_roll + 360.0f;

    float diff_pitch = novo_pitch - orientacaoFiltrada.pitch;
    if (diff_pitch > 180.0f) novo_pitch = novo_pitch - 360.0f;
    if (diff_pitch < -180.0f) novo_pitch = novo_pitch + 360.0f;

    if (novo_roll > 180.0f) novo_roll = novo_roll - 360.0f;
    if (novo_roll <= -180.0f) novo_roll = novo_roll + 360.0f;
    if (novo_pitch > 180.0f) novo_pitch = novo_pitch - 360.0f;
    if (novo_pitch <= -180.0f) novo_pitch = novo_pitch + 360.0f;

    orientacaoFiltrada.roll = novo_roll;
    orientacaoFiltrada.pitch = novo_pitch;

    return ultimaConversao;
}

Mpu6050::Orientacao Mpu6050::obterOrientacaoAcelerometro() const {
    Orientacao out{0,0};
    if (!ultimaConversao.ok) return out;
    calcularAngulosAcelerometro(ultimaConversao, out);
    return out;
}
Mpu6050::Orientacao Mpu6050::obterOrientacaoFiltrada() const { return orientacaoFiltrada; }
float Mpu6050::obterTemperaturaC() const { return ultimaConversao.tempC; }
