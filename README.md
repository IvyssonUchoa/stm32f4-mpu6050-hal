# MPU6050 STM32F4xx HAL Library

Uma biblioteca em C para integração do sensor inercial MPU6050 com microcontroladores da família STM32F4, utilizando a biblioteca HAL (Hardware Abstraction Layer) da STMicroelectronics.

Além da leitura bruta dos eixos do acelerômetro e giroscópio, esta biblioteca implementa o calculo de Filtro Complementar para Roll/Pitch e algoritmo ZUPT (Zero Velocity Update) para mitigação do *drift* no eixo Yaw.

## Funcionalidades

* **Leitura I2C:** Funções diretas para extrair dados brutos e convertê-los para unidades físicas (`g` para aceleração e `°/s` para giroscópio).
* **Cálculo de Ângulos:** Estimação de *Roll* e *Pitch* baseada exclusivamente no acelerômetro.
* **Filtro Complementar:** Fusão dos dados do acelerômetro e giroscópio para ângulos de *Roll* e *Pitch*.
* **ZUPT (Zero Velocity Update):** Detecção de estado estático para calibração contínua do *bias* do giroscópio no eixo Z, reduzindo o *drift* acumulado no cálculo de *Yaw*.

## Requisitos

* Microcontrolador da família STM32F4.
* Framework STM32 HAL.
* Barramento I2C configurado (ex: via STM32CubeIDE).
* Habilitar suporte a ponto flutuante (FPU) no seu projeto para melhor performance matemática (`math.h`).

## Como instalar

1. Clone este repositório ou faça o download dos arquivos.
2. Copie o arquivo `MPU6050.h` para o diretório `Inc/` ou `Core/Inc/` do seu projeto.
3. Copie o arquivo `MPU6050.c` para o diretório `Src/` ou `Core/Src/` do seu projeto.
4. Inclua o header no seu arquivo principal:
   ```c
   #include "MPU6050.h"

## Como utilizar

A biblioteca foi projetada para ser executada em um fluxo sequencial dentro do loop principal (`while(1)`):

### `MPU6050_t mpu`
Cria um objeto MPU para armazenamento de todos os dados

### `void MPU6050_Init(MPU6050_t *mpu, I2C_HandleTypeDef *hi2c)`
Inicializa a estrutura de dados do sensor e vincula o barramento I2C.
* Zera os ângulos iniciais, define o peso do filtro complementar (`alpha = 0.98f`) e zera o bias do giroscópio. **Deve ser chamada antes do loop principal.**
* **Parâmetros:**
  * `mpu`: Ponteiro para a estrutura de dados do MPU6050.
  * `hi2c`: Ponteiro para o handle do I2C gerado pela HAL (ex: `&hi2c1`).

### `void MPU6050_Update(MPU6050_t *mpu)`
Extrai os dados brutos de aceleração (X, Y, Z) e rotação (X, Y, Z), converte-os para valores físicos reais e os armazena nas variáveis `Ax, Ay, Az` e `Gx, Gy, Gz` da estrutura MPU6050.

### `void MPU6050_ComputeAngles(MPU6050_t *mpu)`
Calcula o roll_acc e pitch_acc e os armazena nas variáveis `roll_acc` e `pitch_acc` da estrutura MPU6050.

Estes valores são ruidosos em movimento, mas não sofrem *drift* ao longo do tempo.

### `void MPU6050_ComputeComplementary(MPU6050_t *mpu)`
Aplica o filtro de fusão de sensores para obter os ângulos definitivos de Roll e Pitch.

Salva os valores calculados de `roll` e `pitch` da estrutura MPU6050.

* **Importante:** Antes de chamar esta função, você deve atualizar a variável `mpu->dt` com o tempo em segundos percorrido desde a última leitura (Delta Time).

### `void MPU6050_UpdateYawZUPT(MPU6050_t *mpu)`
Calcula o eixo Z (Yaw) com correção dinâmica de erro.
* Integra os dados do giroscópio no eixo Z para obter o Yaw. 

Verifica através da função interna `MPU6050_IsStatic()` se a placa está parada. Se estiver estática, o algoritmo calibra o erro (*bias*) do giroscópio e zera a velocidade de rotação.

---

### Gerenciamento do Delta Time (`dt`)
Conforme demonstrado no exemplo, o cálculo preciso dos ângulos depende do intervalo de tempo entre as leituras. É obrigatório calcular e atribuir o `dt` no loop principal:

```c
uint32_t prev = HAL_GetTick();
uint32_t now = HAL_GetTick();
mpu.dt = (now - prev) / 1000.0f; // Conversão de milissegundos para segundos
prev = now;