#ifndef MPU6050_H
#define MPU6050_H

#include <cstdint>
#include <cmath>
#include "hardware/i2c.h"

class Mpu6050 {
public:
    
    enum class FaixaAcelerometro { G2 = 0, G4 = 1, G8 = 2, G16 = 3 };
    enum class FaixaGiroscopio  { DPS250 = 0, DPS500 = 1, DPS1000 = 2, DPS2000 = 3 };

    
    struct DadosBrutos {
        bool    ok;
        int16_t ax, ay, az;
        int16_t gx, gy, gz;
        int16_t tempRaw;
    };

    struct DadosConvertidos {
        bool  ok;
        float axG, ayG, azG;
        float gxDps, gyDps, gzDps;
        float tempC;
    };
    
    struct Orientacao {
        float pitch; // graus
        float roll;  // graus
    };
    struct OffsetsGiroscopio {
        float x, y, z;
    };

    Mpu6050(i2c_inst_t* i2c,
            uint8_t pinoSda,
            uint8_t pinoScl,
            uint32_t frequenciaI2cHz = 400000,
            uint8_t endereco = 0x68);

    bool iniciarSensor();           // inicializa I2C e o sensor
    DadosConvertidos atualizar();   // lê, converte e atualiza filtro; devolve leituras convertidas

    
    Mpu6050& definirFaixaAcelerometro(FaixaAcelerometro faixa);
    Mpu6050& definirFaixaGiroscopio (FaixaGiroscopio faixa);
    Mpu6050& definirDlpf(uint8_t cfg_0_a_6);
    Mpu6050& definirDivisorTaxaAmostragem(uint8_t div);
    Mpu6050& definirGanhoComplementar(float alpha_entre_0_e_1);
    bool aplicarConfiguracao();

    
    bool calibrarGiroscopio(uint16_t amostras = 500, uint16_t atraso_ms = 2);
    OffsetsGiroscopio obterOffsetsGiroscopio() const;

    
    DadosBrutos      lerBruto();
    DadosConvertidos lerConvertido();
    Orientacao       obterOrientacaoAcelerometro() const;
    Orientacao       obterOrientacaoFiltrada() const;
    float            obterTemperaturaC() const;

private:
    
    static constexpr uint8_t regDivTaxaAmostragem = 0x19; // SMPLRT_DIV
    static constexpr uint8_t regConfig            = 0x1A; // CONFIG
    static constexpr uint8_t regConfigGiro        = 0x1B; // GYRO_CONFIG
    static constexpr uint8_t regConfigAccel       = 0x1C; // ACCEL_CONFIG
    static constexpr uint8_t regAccelXoutH        = 0x3B; // ACCEL_XOUT_H
    static constexpr uint8_t regTempOutH          = 0x41; // TEMP_OUT_H
    static constexpr uint8_t regGiroXoutH         = 0x43; // GYRO_XOUT_H
    static constexpr uint8_t regSignalReset       = 0x68; // SIGNAL_PATH_RESET
    static constexpr uint8_t regPwrMgmt1          = 0x6B; // PWR_MGMT_1
    static constexpr uint8_t regWhoAmI            = 0x75; // WHO_AM_I

    static constexpr float pi = 3.14159265358979323846f;
    
    i2c_inst_t*       i2cInst;
    uint8_t           sdaPino;
    uint8_t           sclPino;
    uint32_t          i2cFrequenciaHz;
    uint8_t           endereco;

    FaixaAcelerometro faixaAcelerometro;
    FaixaGiroscopio   faixaGiroscopio;
    uint8_t           dlpfConfig;                // 0..6
    uint8_t           divisorTaxaAmostragem;     // taxa = base/(1+div) (base 1kHz com DLPF ligado)
    float             ganhoComplementar;         // 0..1

    OffsetsGiroscopio offsetsGiroscopio {0,0,0};
    DadosConvertidos  ultimaConversao {false, 0,0,0, 0,0,0, 0};
    Orientacao        orientacaoFiltrada {0, 0};
    uint64_t          ultimoUs = 0;
    
    bool escreverRegistrador(uint8_t reg, uint8_t dado) const;
    bool lerRegistradores(uint8_t reg_inicio, uint8_t* buf, int len) const;

    float lsbPorG()    const;
    float lsbPorDps()  const;

    void calcularAngulosAcelerometro(const DadosConvertidos& s, Orientacao& out) const;
};

#endif
