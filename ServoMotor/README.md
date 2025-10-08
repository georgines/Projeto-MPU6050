# ServoMotor

Biblioteca C++ para o Raspberry Pi Pico W que abstrai o controle de servomotores padrão usando o hardware PWM do RP2040. A classe `ServoMotor` cuida da configuração do clock PWM, cálculo de níveis e conversão de ângulos em pulsos, permitindo posicionamento preciso sem lidar diretamente com registradores de baixo nível.

## Recursos principais

- Inicialização automatizada do bloco PWM com cálculo de divisor e `wrap` adequados para a frequência desejada.
- Conversão de ângulos (0° a 180° por padrão) em pulsos de 1 a 2 ms com arredondamento seguro de níveis PWM.
- Ajuste dinâmico de faixa de pulsos para servos com limites personalizados.
- Atualização direta de largura de pulso em microssegundos preservando o ângulo em cache.
- Consulta do último ângulo aplicado para sincronizar lógicas externas.

## Requisitos

- Raspberry Pi Pico W (RP2040) com SDK 2.2.0.
- Ferramentas de build configuradas com CMake e Ninja (estrutura padrão do Pico SDK).
- Pino com função PWM disponível e alimentação compatível com o servo utilizado. O exemplo deste repositório utiliza:
  - Frequência PWM de 50 Hz (período de 20 ms).
  - Pulso mínimo de 1000 µs e máximo de 2000 µs.
  - Pino GP4 conectado ao sinal do servo (com fonte de alimentação externa compartilhando GND).

## Como adicionar ao seu projeto

1. Garanta que a pasta `ServoMotor` esteja dentro do diretório raiz do seu projeto (ao lado do `CMakeLists.txt` principal).
2. No `CMakeLists.txt` principal, inclua a subpasta e vincule a biblioteca ao seu executável:

```cmake
add_subdirectory(ServoMotor)

add_executable(seu_programa
    main.cpp
    # outros fontes
)

target_link_libraries(seu_programa
    PRIVATE
        ServoMotor
)
```

3. Certifique-se de alimentar o servo com corrente adequada e compartilhar o terra com a placa.

## Exemplo de uso rápido

```cpp
#include "pico/stdlib.h"
#include "ServoMotor.h"

#define PINO_SERVO  4u;
#define FREQUENCIA_SERVO_HZ ServoMotor::FREQUENCIA_PWM_PADRAO_HZ
#define PULSO_MINIMO_US ServoMotor::PULSO_MINIMO_US
#define PULSO_MAXIMO_US ServoMotor::PULSO_MAXIMO_US

int main() {
    stdio_init_all();

    ServoMotor servo(PINO_SERVO, PULSO_MINIMO_US, PULSO_MAXIMO_US, FREQUENCIA_SERVO_HZ);

    if (!servo.inicializarServo()) {
        while (true) {
            tight_loop_contents();
        }
    }

    servo.definirAngulo(90.0f);

    while (true) {
        servo.definirAngulo(45.0f);
        sleep_ms(1000);

        servo.definirAngulo(135.0f);
        sleep_ms(1000);
    }
}
```

### Pontos de atenção no exemplo

- `stdio_init_all` não é obrigatório; utilize apenas se precisar de logs via USB/UART.
- A fonte de alimentação do servo deve ser independente quando necessário, sempre com terra comum ao Pico.

## Boas práticas

- Inicialize o servo apenas após configurar o pino e a alimentação.
- Ao alternar rapidamente ângulos, mantenha delays adequados (`sleep_ms`) para evitar consumo excessivo e aquecimento do servo.
