# Sistema de Controle e Monitoramento com MPU6050

## O que é o projeto

Este projeto implementa um sistema de controle e monitoramento de movimento utilizando o sensor MPU6050 no microcontrolador Raspberry Pi Pico W (RP2040). O sistema realiza leitura de dados de aceleração e rotação, processa essas informações para calcular ângulos de inclinação, controla dinamicamente um servo motor baseado na posição detectada e exibe informações em tempo real tanto via comunicação serial quanto em um display OLED.

## Funcionalidades

- Leitura de dados do acelerômetro e giroscópio do sensor MPU6050 via protocolo I2C
- Processamento de dados com filtro complementar para cálculo preciso dos ângulos de orientação (pitch e roll)
- Calibração automática do giroscópio para eliminação de offset
- Controle dinâmico de servo motor 9G SG90 baseado no ângulo de inclinação (pitch)
- Exibição de dados em tempo real via comunicação serial UART
- Interface visual através de display OLED SSD1306 128x64 pixels
- Sistema de alerta visual quando o ângulo ultrapassa limites configurados
- Arquitetura modular com bibliotecas específicas para cada periférico

## Demonstração do Sistema

### Saída Serial UART
![Resultado UART](img/resultado_uart.png)

### Display OLED
![Resultado Display](img/resultado_display.jpeg)

## Estrutura de Arquivos

```
Projeto MPU6050/
├── main.cpp                    # Programa principal do sistema
├── CMakeLists.txt             # Configuração de build do projeto
├── pico_sdk_import.cmake      # Importação do SDK do Pico
├── README.md                  # Documentação do projeto
├── lib/                       # Bibliotecas externas
│   └── u8g2pico/             # Driver para display OLED
│       ├── u8g2pico.c        # Implementação do driver
│       ├── u8g2pico.h        # Interface do driver
│       └── lib/
│           └── u8g2/         # Biblioteca gráfica U8G2
├── Mpu6050/                   # Biblioteca do sensor IMU
│   └── src/
│       ├── Mpu6050.cpp       # Implementação da classe MPU6050
│       └── Mpu6050.h         # Interface da classe MPU6050
├── PortaSerial/               # Biblioteca para comunicação UART
│   └── src/
│       ├── PortaSerial.cpp   # Implementação da comunicação serial
│       └── PortaSerial.h     # Interface da comunicação serial
└── ServoMotor/                # Biblioteca do servo motor
    └── src/
        ├── ServoMotor.cpp    # Implementação do controle PWM
        └── ServoMotor.h      # Interface do controle PWM
```

## Conexão com os Periféricos

### MPU6050 (Sensor IMU)
- **Interface:** I2C0
- **SDA:** GP0
- **SCL:** GP1
- **Endereço I2C:** 0x68
- **Alimentação:** 3.3V

### Display OLED SSD1306
- **Interface:** I2C1
- **SDA:** GP14
- **SCL:** GP15
- **Endereço I2C:** 0x3C
- **Resolução:** 128x64 pixels
- **Alimentação:** 3.3V

### Servo Motor 9G SG90
- **Interface:** PWM
- **Pino de Controle:** GP4
- **Frequência:** 50Hz
- **Faixa de Ângulo:** 0° a 180°
- **Alimentação:** 5V (fonte externa recomendada)

### Comunicação Serial
- **Interface:** UART1
- **TX:** GP8
- **RX:** GP9
- **Baud Rate:** 115200
- **Protocolo:** 8N1

---

**Desenvolvido por: Georgines Bezerra Pereira © 2025**
