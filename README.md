# Trabalho - Sistemas Embarcados para Veículos Aéreos

Fork do repositório base da disciplina, com o firmware YMFC-AL (controlador de voo de quadricóptero com Arduino Uno e MPU-6050). Aqui estão as alterações que fizemos no código, o porquê de cada uma e o resultado da compilação.

## Integrantes

| Nome | NUSP |
|---|---|
| Alexandre Bueno Zapaterra Filho | 15746448 |
| Guilherme Silva Módolo | 6010086 |
| Lucas Gomes Pacheco | 15697253 |
| Lucas Iglesias Ribeiro Siqueira | 15639549 |
| Rafael Sousa Coelho de Oliveira | 15641344 |

## Estrutura do repositório

- `YMFC-AL_setup/`: configura o receptor e o giroscópio e grava as configurações na EEPROM
- `YMFC-AL_esc_calibrate/`: calibração dos ESCs e teste dos motores e da vibração
- `YMFC-AL_Flight_controller/`: o controlador de voo em si (PID + auto level)

Os programas são usados nessa ordem (setup, depois esc_calibrate, depois o flight controller) e todos no mesmo Arduino, já que o controlador de voo lê da EEPROM o que o setup gravou.

## Como o controlador funciona

O loop principal roda com período fixo de 4 ms, ou seja, 250 Hz. Em cada ciclo acontece o seguinte:

1. Os pulsos do receptor chegam nos pinos 8 a 11 e são medidos pela interrupção de mudança de pino (PCINT0). Depois são convertidos para a faixa de 1000 a 2000 µs com os limites salvos na EEPROM.
2. O MPU-6050 é lido por I2C a 400 kHz. O acelerômetro está configurado em ±8 g e o giroscópio em ±500 °/s, o que dá 65,5 LSB por °/s.
3. O ângulo é estimado por um filtro complementar: integra o giroscópio a cada ciclo e corrige aos poucos com o ângulo do acelerômetro (pesos 0,9996 e 0,0004).
4. No modo auto level o ângulo entra como correção no setpoint de velocidade angular, e os três PIDs (roll, pitch e yaw) calculam a saída.
5. A saída dos PIDs é somada ao acelerador para cada um dos 4 motores, com compensação da tensão da bateria. Os pulsos dos ESCs são gerados "na mão" nos pinos 4 a 7, todos subindo juntos no início do ciclo.

Como o ângulo é calculado com `ângulo += leitura * (1 / (250 * 65,5))`, o loop tem que durar exatamente 4 ms, senão o ângulo sai errado. Por isso tomamos cuidado para as mudanças não aumentarem muito o tempo de processamento.

## Alterações

### 1. Cada sketch na sua pasta

No repositório base os três `.ino` estavam soltos na raiz. O Arduino IDE exige que o arquivo principal fique numa pasta com o mesmo nome dele, e se tiver mais de um `.ino` na mesma pasta ele junta tudo num programa só. Do jeito que estava, o IDE pedia para mover o arquivo, e com os três juntos a compilação dava erro de `setup()` e `loop()` duplicados.

### 2. Pulso dos ESCs e estouro do micros()

O fim de cada pulso era calculado como um instante absoluto (`timer_channel_1 = esc_1 + loop_timer`) e comparado com o `micros()`. Só que o `micros()` é um `unsigned long` e volta para zero a cada 71,6 minutos mais ou menos. Se o pulso começa logo antes de estourar, a soma `esc_1 + loop_timer` também estoura e vira um número pequeno. Aí a comparação `timer_channel_1 <= micros()` já dá verdadeiro na hora e o pulso sai com quase 0 µs, ou seja, um ciclo com os motores no mínimo no meio do voo.

Mudamos para comparar o tempo que passou desde a subida do pulso: `micros() - loop_timer >= esc_1`. Como a subtração é entre dois `unsigned long`, o estouro se cancela e a conta continua certa. A espera do loop (`micros() - loop_timer < 4000`) já era feita desse jeito. No `esc_calibrate` a espera era `zero_timer + 4000 > micros()`, com o mesmo problema, e corrigimos lá também.

### 3. Checagem do tipo de giroscópio

O código original tinha isso:

```c
if(eeprom_data[31] == 2 || eeprom_data[31] == 3)delay(10);
```

Pelo comentário, a ideia era parar o programa se o setup tivesse sido feito sem o MPU-6050, mas esse `if` só espera 10 ms e continua, e o controlador roda com um sensor que ele não sabe ler. Trocamos por `while(eeprom_data[31] != 1)`, que trava o programa piscando o LED. Assim também cobre o caso de ter lixo na EEPROM.

### 4. Leitura do I2C

- Colocamos `Wire.setWireTimeout(3000, true)`. Sem timeout, um ruído ou mau contato no barramento pode travar a biblioteca Wire para sempre, e os ESCs ficam parados no último pulso. Com o timeout a operação é cancelada e o barramento é reiniciado.
- No AVR o `Wire.requestFrom()` já espera a leitura terminar e retorna quantos bytes chegaram. O código original ignorava esse retorno e depois ficava em `while(Wire.available() < 14);`, que vira loop infinito se a leitura falhar. Agora os dados só são usados se chegaram os 14 bytes. Se não chegaram, ficam os valores anteriores e o LED acende.
- A subtração do offset de calibração do giroscópio estava fora do bloco da leitura, então numa leitura com falha o offset seria descontado de novo do valor antigo. Passamos para dentro do bloco.
- Em `set_gyro_registers()`, a verificação do registrador 0x1B também passou a usar o retorno do `requestFrom()`.
- A conversão dos canais do receptor estava entre o `requestFrom()` e o `while(Wire.available())`, como se rodasse enquanto os dados chegavam. Como o `requestFrom()` já espera tudo chegar, isso não acontecia de verdade, então movemos a conversão para depois da leitura. Ela continua sendo feita no mesmo lugar do loop, enquanto os pulsos dos ESCs estão em nível alto.

### 5. Leitura do receptor com interrupção

O vetor `receiver_input[]` é escrito na ISR e lido no loop, mas não era `volatile`. Sem isso o compilador pode deixar o valor num registrador e não ler de novo da memória. Além disso cada posição é um `int` de 2 bytes, e o ATmega328 é de 8 bits, então a cópia é feita em duas instruções e a interrupção pode cair bem no meio. Nesse caso o byte alto de um pulso se mistura com o byte baixo de outro. Por exemplo, se o valor passa de 1535 (0x05FF) para 1536 (0x0600) durante a cópia, o loop pode ler 1280 (0x0500) ou 1791 (0x06FF).

Declaramos o vetor como `volatile` e fazemos a cópia entre `noInterrupts()` e `interrupts()`. As interrupções ficam desligadas só por alguns ciclos de clock. Os `receiver_input_channel_x` deixaram de ser `volatile`, porque não são usados na ISR.

### 6. Failsafe de perda de sinal

O código original não fazia nada se o rádio perdesse o sinal. O `receiver_input[]` ficava com o último valor recebido e o drone seguia com o último comando indefinidamente.

O que fizemos:

- A ISR agora só aceita pulsos entre 900 e 2100 µs (o resto é ruído ou mau contato) e salva o instante do último pulso válido de cada canal.
- Se algum canal fica mais de 100 ms sem pulso válido, a função `check_failsafe()` coloca roll, pitch e yaw no centro, e o auto level segura o drone nivelado. O acelerador parte do último valor recebido (no máximo 1500 µs) e vai descendo 1 µs a cada 4 ciclos, uns 62 µs por segundo, até chegar em 1100 µs. Aí os motores são desarmados. O LED fica aceso durante o failsafe.
- Enquanto o failsafe está ativo não dá para armar os motores.
- Se o sinal voltar, o controle volta para o rádio.

É um failsafe bem simples. O controlador não sabe a altura do drone, então deixamos a descida lenta de propósito. Ele também só funciona com receptor que para de mandar pulso quando perde o sinal. Os que ficam repetindo o último valor precisam ter o failsafe configurado no próprio receptor.

### 7. PID: termo D calculado sobre a medida

No original o termo D era `Kd * (erro - erro_anterior)`, com `erro = gyro - setpoint`. Toda vez que o setpoint muda de uma vez, a derivada do erro dá um pico (o chamado derivative kick). E isso acontece direto: o receptor manda um quadro a cada 20 ms, ou seja, a cada 5 ciclos do loop. O setpoint fica parado 5 ciclos e depois pula. Mexendo o stick 100 µs entre um quadro e outro, o setpoint pula uns 33 °/s em um ciclo. Com `Kd = 12` isso dá um pico de cerca de 400 µs na saída, que já é o limite do PID (±400).

Mudamos para o D usar só a variação da medida: `Kd * (gyro - gyro_anterior)`. Para perturbações de fora, como vento, não muda nada, porque nesse caso o setpoint está parado. Só some o pico causado pelo comando. Ao armar, `gyro_anterior` começa com a leitura atual para não ter salto no primeiro ciclo.

### 8. PID: integrador parado no chão

Com os motores armados e o acelerador no mínimo, o drone está no chão e não tem como corrigir o ângulo. Se o chão for inclinado, o integrador ia acumulando até o limite e o drone saía torto, ou até tombava, na decolagem. Agora o termo I só acumula com o acelerador acima de 1100 µs (`PID_I_THROTTLE_MIN`). Abaixo disso ele fica congelado. Preferimos não zerar para não perder o valor se o piloto baixar muito o acelerador numa descida rápida.

### 9. Constantes com nome

Os valores 0.0000611, 0.000001066, 65.5 e 4000 apareciam soltos pelo código. Viraram constantes calculadas a partir do período do loop e da sensibilidade do giroscópio:

```c
#define LOOP_PERIOD_US          4000
#define GYRO_LSB_PER_DPS        65.5
#define GYRO_ANGLE_FACTOR       (LOOP_PERIOD_US / 1000000.0 / GYRO_LSB_PER_DPS)  // 0.0000611
#define GYRO_ANGLE_FACTOR_RAD   (GYRO_ANGLE_FACTOR * PI / 180.0)                 // 0.000001066
```

Como são constantes, o compilador já faz a conta na compilação e não muda nada no tempo de execução. A vantagem é que fica claro de onde cada número vem. Aproveitamos para corrigir o comentário original, que dizia `1 / (250Hz / 65.5)` quando o certo é `1 / (250 * 65.5)`.

### 10. Correções menores

- No modo de ângulos do `esc_calibrate` (comando `a`) faltava a proteção contra `asin()` de valor maior que 1, que dá NaN. O controlador de voo já tinha essa proteção.
- Corrigimos dois comentários: o registrador ACCEL_CONFIG é 0x1C (estava 1A) e a leitura começa no 0x3B (estava 43h).
- As variáveis `timer_channel_x` e `esc_timer` não eram mais usadas e foram removidas.

## Compilação

Compilamos com o `arduino-cli` 1.2.0 que vem junto com o Arduino IDE 2, core `arduino:avr` 1.8.6, para o Arduino Uno (ATmega328P). Usamos `--warnings all` e nenhum dos três programas deu aviso.

```
arduino-cli compile -b arduino:avr:uno --warnings all YMFC-AL_Flight_controller
arduino-cli compile -b arduino:avr:uno --warnings all YMFC-AL_esc_calibrate
arduino-cli compile -b arduino:avr:uno --warnings all YMFC-AL_setup
```

No Arduino IDE é só abrir o `.ino` que está dentro de cada pasta e escolher a placa Arduino Uno.

| Sketch | Flash antes | Flash depois | RAM antes | RAM depois |
|---|---|---|---|---|
| Flight_controller | 12374 B (38%) | 12814 B (39%) | 495 B (24%) | 507 B (24%) |
| esc_calibrate | 13042 B (40%) | 13070 B (40%) | 1106 B (54%) | 1098 B (53%) |
| setup | 19890 B (61%) | 19890 B (61%) | 515 B (25%) | 515 B (25%) |

Quase todo o aumento de flash do controlador de voo vem do failsafe. Na RAM entraram os instantes do último pulso de cada canal e as variáveis do failsafe, e saíram os `timer_channel_x`.

## Limitações

- Validamos as mudanças compilando e analisando o código, mas não testamos em voo. Antes de voar, o failsafe tem que ser testado na bancada, sem as hélices, desligando o rádio com os motores armados.
- Não mexemos nos ganhos do PID. Como o termo D mudou, pode ser que precise ajustar um pouco o `pid_d_gain`.
- O `YMFC-AL_setup` ficou igual, porque ele só roda uma vez na bancada e não controla os motores.
