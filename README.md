# balanceBot
Projeto das disciplinas SSC0715 - Sensores Inteligentes e SEM0544 - Redes de Comunicação e Sistemas Embarcados

## Introdução

Esse repositório contém os arquivos utilizados na elaboração de um robô de duas rodas autoequilibrante baseado em FreeRTOS, controlado por um controle de PS4 via Bluetooth.

![Robô equilibrando](media/resultado.gif)


## Lista de peças

| Peça | Quantidade |
| --- | --- |
| ESP32 | 1 |
| MPU6050 | 1 |
| Motor de passo NEMA 17 | 2 |
| Driver de motor de passo STEP/DIR (`A4988`) | 2 |
| Acoplador para Eixo de 5mm | 2 |
| Borracha de vedação 11mmx6mm |1|
| Controle de PS4 (DualShock 4) | 1 |
 
## Mecânica

A ideia era fazer com que o chassi fosse modular, de modo que fosse possível imprimir e testar o encaixe das peças sem desperdiçar tempo ou material. Todos os elementos de fixação utilizados para prender os suportes são do tipo M3. A IMU foi fixada no compartimento do topo, para maximizar a leitura das propriedades dinâmicas.

Na imagem da esquerda é possível ver um suporte removível utilizado durante os testes. Ele limita a inclinação do robô, de modo que, em caso de queda, nenhum componente seja danificado.

![CAD do robô](media/chassi.png)

## Elétrica

A instalação elétrica seguiu o diagrama anexo. O projeto inicial previa um circuito de alimentação próprio (destacado no diagrama como "Alimentação"), com um regulador de tensão LM7805 para gerar os 5 V do ESP32 a partir dos 12 V e capacitores para filtrar a tensão. Esse circuito não foi utilizado na versão final e a alimentação foi feita diretamente por uma fonte de bancada.

![Diagrama elétrico](media/diagrama_eletrico.jpg)


## Software

O código completo roda sobre o FreeRTOS com três tasks:

| Task | Núcleo | Prioridade | Período | Função |
| --- | --- | --- | --- | --- |
| `TaskControl` | 1 | 3 | 5 ms (200 Hz) | Lê o sensor, estima o ângulo, calcula o PD e comanda os motores |
| `TaskBluetooth` | 0 | 2 | 20 ms (50 Hz) | Lê as setas do controle de PS4 |
| `TaskTelemetry` | 0 | 1 | 20 ms (50 Hz) | Lê comandos do Serial e imprime a telemetria |

O controle fica sozinho no núcleo 1, com a maior prioridade. O Bluetooth e o Serial, que são mais lentos e imprevisíveis, ficam no núcleo 0 e não atrasam o equilíbrio.

As tasks se comunicam sem bloqueio:

- **Controle → Telemetria:** fila de tamanho 1, sempre sobrescrita. A telemetria recebe sempre o dado mais recente, e o controle nunca fica bloqueado aguardando.
- **Bluetooth → Controle:** variáveis `volatile` de 32 bits. Cada variável tem um único escritor e, no ESP32, a leitura e a escrita de 32 bits são atômicas, então não é necessário mutex.

### IMU (MPU6050)

Optou-se por não utilizar a biblioteca da Adafruit para o MPU6050 devido ao tempo de resposta. Em vez disso, os registradores da IMU são acessados diretamente via I2C, o que reduz o tempo de cada leitura.

A configuração exige a escrita de apenas dois registradores:

- `0x6B = 0x01`: o MPU6050 inicia em modo sleep e retorna leituras zeradas até ser acordado.
- `0x1A = 0x03`: ativa o filtro passa-baixa interno em 42 Hz. Um filtro de 21 Hz atenuava melhor a vibração dos motores, mas introduzia atraso suficiente para anular o efeito do termo derivativo. O valor de 42 Hz é o compromisso entre os dois efeitos.

As demais configurações (giroscópio ±250 °/s, acelerômetro ±2 g) correspondem ao padrão de fábrica. A cada ciclo são lidos 14 bytes a partir do registrador `0x3B`, dos quais são usados três eixos: acelerômetro X e Z e giroscópio Y.

O I2C é feito por software (bit-banging), controlando os pinos SDA e SCL diretamente. O driver I2C do ESP32 podia travar por até 1 s quando havia erro no barramento, o que derrubava o robô. Na versão por software, cada etapa tem tempo limite de 100 µs e, em caso de erro, o barramento é liberado com 9 pulsos de clock. Uma falha passa a custar menos de 1 ms, e o controle segue com a leitura anterior.

### Filtro complementar

O acelerômetro fornece a direção da gravidade, porém com ruído. O giroscópio fornece um sinal limpo, porém sujeito a deriva quando integrado. O filtro complementar combina os dois:

```
angulo = 0.99 * (angulo + taxa * dt) + 0.01 * angulo_acelerometro
```

Nas variações rápidas prevalece o giroscópio; a longo prazo, o acelerômetro corrige a deriva. O `dt` é o tempo real do ciclo, medido com `micros()`. O comando `0` calibra o offset do giroscópio (média de 200 leituras com o robô parado) e define a posição atual como ponto de equilíbrio.

### Controle

O equilíbrio é feito por um controlador PD. Para manter um pêndulo invertido em pé, a base precisa acelerar na direção da queda; como o motor de passo é comandado em velocidade, a saída do PD é uma aceleração, que é integrada para obter a velocidade enviada aos motores:

```
aceleracao = Kp * (angulo - inclinacao_alvo) + Kd * taxa_filtrada
velocidade = velocidade + aceleracao * dt
```

Para andar, o robô precisa se inclinar. Uma malha de velocidade transforma a diferença entre a velocidade pedida e a velocidade real em um ângulo alvo, limitado a ±6°:

```
inclinacao_alvo = Ks * (velocidade_pedida - velocidade_filtrada)
```

Com a velocidade pedida em zero, essa malha também mantém o robô parado no lugar.

Os ganhos podem ser ajustados em tempo real pelo Serial (`kp=...`, `kd=...`, `ks=...`), sem regravar a placa.

### Motores

Os pulsos dos motores são gerados por uma interrupção de timer de hardware, em vez de uma biblioteca de motor de passo. O timer é configurado para disparar a cada 20 µs (50 kHz), de forma independente das tasks do FreeRTOS, o que mantém o ritmo dos motores regular mesmo enquanto o controle calcula ou a telemetria imprime dados.

A cada execução, a interrupção decide se cada motor deve receber um novo pulso usando um acumulador: a velocidade pedida é somada ao acumulador e, quando ele atinge 50 000, esse valor é subtraído e um pulso é gerado. Como isso acontece 50 000 vezes por segundo, o número de pulsos por segundo fica igual à velocidade pedida. Por exemplo, a 1000 passos/s, um pulso é gerado a cada 50 execuções, ou seja, a cada 1 ms. Quando a divisão não é exata, o resto permanece no acumulador, e a velocidade média se mantém correta.

A task de controle atualiza a velocidade a cada 5 ms por meio da função `setMotores()`, e a interrupção passa a usá-la imediatamente, sem precisar reconfigurar o timer. Um único timer atende os dois motores, e o sentido do motor direito é invertido no software, já que os motores são montados espelhados no chassi.

### Bluetooth

O controle de PS4 é conectado pela biblioteca Bluepad32. A `TaskBluetooth` lê as setas a cada 20 ms:

| Seta | Efeito |
| --- | --- |
| Cima | Anda para frente |
| Baixo | Anda para trás |
| Direita / Esquerda | Faz a curva |

As setas para frente e para trás definem a velocidade pedida, que entra na malha de velocidade. As setas laterais somam velocidade em uma roda e subtraem da outra, com uma rampa curta para que o motor não perca passos.

### Segurança

- O controle só é ativado após o comando `go` e com o robô a menos de 5° do ponto de equilíbrio.
- Acima de 35° o robô é considerado caído e os motores são desligados.
