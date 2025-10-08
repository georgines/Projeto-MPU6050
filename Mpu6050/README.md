# Mpu6050

Biblioteca C++ para o Raspberry Pi Pico W que encapsula a comunicação com o sensor inercial MPU-6050 através da interface I2C, agrupando rotinas de configuração, aquisição e filtragem complementar. A classe `Mpu6050` cuida da inicialização do barramento, leitura de registros, conversão física de grandezas e cálculo de orientação, agilizando o uso do sensor no projeto MineBash.

## Recursos principais

- Inicialização completa do I2C e do dispositivo, incluindo testes de identificação (`WHO_AM_I`).
- Ajuste programático das faixas do acelerômetro e do giroscópio, filtro digital (DLPF) e divisor de taxa de amostragem.
- Filtro complementar adaptativo para combinar aceleração e giroscópio, entregando ângulos `pitch` e `roll` contínuos.
- Calibração simples do giroscópio com cálculo e armazenamento automático dos offsets.
- Leitura bruta ou convertida dos sensores, além de temperatura interna em graus Celsius.

## Requisitos

- Raspberry Pi Pico W (RP2040) com SDK 2.2.0.
- Ferramentas de build configuradas com CMake e Ninja, usando a estrutura padrão do Pico SDK.
- Sensor MPU-6050 ligado ao barramento I2C desejado, com pinos SDA/SCL livres e pull-ups adequados.
- Alimentação 3V3 e, se necessário, conversão de nível para o mesmo domínio do RP2040.

## Como adicionar ao seu projeto

1. Garanta que a pasta `Mpu6050` esteja dentro do diretório raiz do seu projeto (ao lado do `CMakeLists.txt` principal).
2. No `CMakeLists.txt` principal, inclua a subpasta e vincule a biblioteca ao seu executável:

```cmake
add_subdirectory(Mpu6050)

add_executable(seu_programa
    main.cpp
    # outros fontes
)

target_link_libraries(seu_programa
    PRIVATE
        Mpu6050
)
```

3. Certifique-se de habilitar o backend de logs que preferir (`pico_enable_stdio_usb` ou `pico_enable_stdio_uart`) antes de inicializar o sensor, caso deseje imprimir leituras.

## Exemplo de uso rápido

```cpp
#include "pico/stdlib.h"
#include "Mpu6050.h"

#define INTERFACE_I2C i2c0
#define PINO_SDA 16U
#define PINO_SCL 17U

int main() {
    stdio_init_all();

    Mpu6050 imu(INTERFACE_I2C, PINO_SDA, PINO_SCL);

    if (!imu.iniciarSensor()) {
        while (true) {
            printf("Falha ao iniciar MPU-6050\n");
            sleep_ms(1000);
        }
    }

    imu.calibrarGiroscopio();

    while (true) {
        auto leituras = imu.atualizar();

        if (leituras.ok) {
            auto orientacao = imu.obterOrientacaoFiltrada();
            printf("Pitch: %.2f\tRoll: %.2f\tTemp: %.2f C\n",
                   orientacao.pitch,
                   orientacao.roll,
                   imu.obterTemperaturaC());
        }

        sleep_ms(20);
    }
}
```

### Pontos de atenção no exemplo

- A calibração do giroscópio é executada logo após a inicialização. Mantenha o sensor imóvel durante essa etapa.
- Ajuste os pinos SDA/SCL e a instância de I2C (`i2c0`/`i2c1`) conforme o seu hardware.
- O exemplo imprime resultados pela USB graças ao `stdio_init_all()`; adapte para o backend de logs que estiver utilizando.

## API e exemplos da classe `Mpu6050`

Inicializa o sensor e aplica a configuração padrão (faixa ±2 g, ±250 dps, DLPF=3, 1 kHz / (1 + 9)).

```cpp
Mpu6050 imu(i2c0, 16, 17);
imu.iniciarSensor();
```

Altera as faixas do acelerômetro e do giroscópio antes de aplicar a configuração.

```cpp
imu.definirFaixaAcelerometro(Mpu6050::FaixaAcelerometro::G4)
   .definirFaixaGiroscopio(Mpu6050::FaixaGiroscopio::DPS500)
   .aplicarConfiguracao();
```

Configura filtro digital, divisor de amostragem e ganho do filtro complementar.

```cpp
imu.definirDlpf(2)
   .definirDivisorTaxaAmostragem(4)
   .definirGanhoComplementar(0.95f)
   .aplicarConfiguracao();
```

Atualiza as leituras convertidas e alimenta o filtro complementar interno.

```cpp
auto dados = imu.atualizar();
if (dados.ok) {
    printf("gx: %.2f dps\n", dados.gxDps);
}
```

Retorna a orientação calculada apenas pelo acelerômetro.

```cpp
auto orientacao_acc = imu.obterOrientacaoAcelerometro();
printf("Pitch ACC: %.2f\n", orientacao_acc.pitch);
```

Obtém os ângulos filtrados e contínuos.

```cpp
auto orientacao = imu.obterOrientacaoFiltrada();
printf("Roll filtrado: %.2f\n", orientacao.roll);
```

Executa calibração do giroscópio com parâmetros customizados e lê offsets resultantes.

```cpp
if (imu.calibrarGiroscopio(1000, 1)) {
    auto offsets = imu.obterOffsetsGiroscopio();
    printf("Offsets: %.3f %.3f %.3f\n", offsets.x, offsets.y, offsets.z);
}
```

Lê dados brutos diretamente dos registradores.

```cpp
auto brutos = imu.lerBruto();
if (brutos.ok) {
    printf("AX raw: %d\n", brutos.ax);
}
```

Consulta a temperatura interna já convertida em graus Celsius.

```cpp
printf("Temperatura: %.2f C\n", imu.obterTemperaturaC());
```

## Boas práticas

- Execute `calibrarGiroscopio` sempre que o dispositivo for religado ou o sensor trocar de posição fixa.
- Aplique `definirGanhoComplementar` para ajustar a resposta do filtro ao seu cenário (maior valor privilegia o giroscópio).
- Aguarde algumas leituras para estabilizar o filtro complementar antes de usar os ângulos filtrados em controle.
- Evite leituras com o sensor em vibração intensa ao calibrar; isso compromete os offsets calculados.
