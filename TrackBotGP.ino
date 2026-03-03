#include <U8g2lib.h>           // Biblioteca para controlar o display OLED
#include <U8x8lib.h>           // Biblioteca auxiliar do U8g2
#include <SPI.h>               // Biblioteca para comunicação SPI (necessária para algumas versões do U8g2)
#include <Wire.h>              // Biblioteca para comunicação I2C (usada pelo OLED)

// CONFIGURAÇÃO DO OLED (Mantido _1_ para poupar memória RAM)
// Inicializa o display SH1106 de 128x64 pixels com comunicação I2C por software
// Pinos: SCL=7, SDA=4, sem pino de reset
U8G2_SH1106_128X64_NONAME_1_SW_I2C u8g2(U8G2_R0, 7, 4, U8X8_PIN_NONE);

//PINOS
// Pinos do motor A (esquerdo)
const int pinoDirA = 12;       // Define a direção do motor A
const int pinoPwmA = 3;        // Controla a velocidade do motor A (PWM)
const int pinoBrakeA = 9;      // Ativa o travão do motor A

// Pinos do motor B (direito)
const int pinoDirB = 13;       // Define a direção do motor B
const int pinoPwmB = 11;       // Controla a velocidade do motor B (PWM)
const int pinoBrakeB = 8;      // Ativa o travão do motor B

// Pinos dos sensores infravermelhos (linha preta)
const int pinoS1 = A4;         // Sensor 1 (extrema esquerda)
const int pinoS2 = A3;         // Sensor 2 (esquerda)
const int pinoS3 = A2;         // Sensor 3 (centro)
const int pinoS4 = A1;         // Sensor 4 (direita)
const int pinoS5 = A0;         // Sensor 5 (extrema direita)

// Outros sensores e atuadores
const int pinoLDR = A5;        // Sensor de luz (deteção do sinal de partida)
const int pinRed = 9;          // LED RGB - componente vermelho
const int pinGreen = 10;       // LED RGB - componente verde
const int pinBlue = 6;         // LED RGB - componente azul

//CONFIGURAÇÃO MOTORES
const bool INVERTER_MOTOR_A = true;   // Inverte a direção do motor A se necessário
const bool INVERTER_MOTOR_B = false;  // Inverte a direção do motor B se necessário
int vBase = 255;                      // Velocidade base dos motores (0-255)

// Valores de arranque (PWM inicial para cada motor)
const int PWM_ARRANQUE_ESQ = 140;     // PWM inicial do motor esquerdo
const int PWM_ARRANQUE_DIR = 150;     // PWM inicial do motor direito

//PID
float Kp = 0.45;               // Constante proporcional do PID (resposta imediata ao erro)
float Kd = 19.1;               // Constante derivativa do PID (previne oscilações)
float erroAnterior = 0;        // Guarda o erro da iteração anterior para calcular a derivada
int LIMIAR_LINHA = 0;          // Valor de threshold para detetar a linha preta (definido na calibração)

//VARIÁVEIS DE COMPETIÇÃO
int estadoCorrida = 0;            // 0=Arranque, 1=Corrida, 2=Fim da prova
int voltas = 1;                // Contador de voltas (começa na volta 1)
unsigned long tempoInicioCorrida = 0;      // Timestamp do início da corrida
unsigned long tempoUltimaMeta = 0;         // Timestamp da última passagem pela meta
unsigned long temposVolta[4] = {0, 0, 0, 0}; // Array para guardar os tempos de cada volta
bool jaParouNaBox = false;     // Flag para garantir que só para nas boxes uma vez

//PROTÓTIPOS
// Declaração antecipada das funções (permite usar as funções antes de serem definidas)
void controlarMotores(int,int);
void controlarMotorA(int);
void controlarMotorB(int);
void setCor(int r, int g, int b);
void verificarRegrasCompeticao(long r1, long r5, long r3, long r4, long r2);
void desenharTexto(const char* texto);
void atualizarOledVoltas();
void mostrarResumoFinal();

void setup() {
  // Configuração dos pinos dos motores como saídas
  pinMode(pinoDirA,OUTPUT);
  pinMode(pinoPwmA,OUTPUT);
  pinMode(pinoBrakeA,OUTPUT);
  pinMode(pinoDirB,OUTPUT);
  pinMode(pinoPwmB,OUTPUT);
  pinMode(pinoBrakeB,OUTPUT);
  
  // Desativa os travões dos motores (LOW = sem travão)
  digitalWrite(pinoBrakeA,LOW);
  digitalWrite(pinoBrakeB,LOW);
  
  // Configuração dos sensores de linha como entradas
  pinMode(pinoS1,INPUT);
  pinMode(pinoS2,INPUT);
  pinMode(pinoS3,INPUT);
  pinMode(pinoS4,INPUT);
  pinMode(pinoS5,INPUT);
  
  // Configuração do sensor de luz e LED RGB
  pinMode(pinoLDR, INPUT_PULLUP);  // Resistência pull-up interna ativada
  pinMode(pinRed, OUTPUT);
  pinMode(pinGreen, OUTPUT);
  pinMode(pinBlue, OUTPUT);
  
  u8g2.begin();  // Inicializa o display OLED
  
  // 1. CALIBRAÇÃO DOS SENSORES
  setCor(255, 140, 0);  // LED laranja indica calibração em curso
  delay(300);
  desenharTexto("A CALIBRAR...");  // Mostra mensagem no OLED
  delay(500);
  
  // Lê os sensores extremos (S1 e S5) sobre fundo branco
  // 1023 - analogRead inverte o valor (branco = valor alto)
  long leituraBranco = (1023 - analogRead(pinoS1)) + (1023 - analogRead(pinoS5));
  leituraBranco = leituraBranco / 2;  // Calcula a média
  
  // Define o limiar: valores acima deste são considerados linha preta
  LIMIAR_LINHA = leituraBranco + 150;
  delay(500);
  
  // 2. ESPERA PELA LUZ DE PARTIDA
  setCor(0, 255, 0);  // LED verde indica "pronto para arrancar"
  desenharTexto("AGUARDA LUZ...");
  
  // Lê o valor base de luz ambiente
  int luzBase = analogRead(pinoLDR);
  int gatilho = luzBase - 150;  // Gatilho de deteção (luz mais intensa)
  
  // Loop de espera até detetar o flash de luz
  while(true) {
    if (analogRead(pinoLDR) < gatilho) break;  // Valor menor = mais luz
    delay(10);
  }
  
  // 3. ARRANQUE DA CORRIDA
  atualizarOledVoltas();  // Mostra "Volta 1" no OLED
  estadoCorrida = 1;  // Muda estado para "Corrida"
  controlarMotores(PWM_ARRANQUE_ESQ, PWM_ARRANQUE_DIR);  // Inicia movimento
  delay(500);  // Aguarda meio segundo
  u8g2.clear();  // Limpa o display
  
  // Regista os timestamps de início
  tempoInicioCorrida = millis();
  tempoUltimaMeta = millis();
}

void loop() {
  // FIM DA PROVA
  if (estadoCorrida == 2) {
    controlarMotores(0, 0);  // Para os motores
    mostrarResumoFinal();    // Mostra estatísticas finais no OLED
    
    // LED branco a piscar infinitamente (sinal de fim)
    while(true) {
      setCor(255, 255, 255);  // Branco ligado
      delay(500);
      setCor(0, 0, 0);        // Apagado
      delay(500);
    }
  }
  
  // Lê os 5 sensores de linha (invertido: valores altos = linha preta)
  long r1 = 1023 - analogRead(pinoS1);  // Sensor extrema esquerda
  long r2 = 1023 - analogRead(pinoS2);  // Sensor esquerda
  long r3 = 1023 - analogRead(pinoS3);  // Sensor centro
  long r4 = 1023 - analogRead(pinoS4);  // Sensor direita
  long r5 = 1023 - analogRead(pinoS5);  // Sensor extrema direita
  
  // Verifica condições especiais (meta, boxes, etc.)
  verificarRegrasCompeticao(r1, r5, r3, r4, r2);
  
  // Aplica o limiar: valores abaixo são considerados fundo branco (= 0)
  if (r1 < LIMIAR_LINHA) r1 = 0;
  if (r2 < LIMIAR_LINHA) r2 = 0;
  if (r3 < LIMIAR_LINHA) r3 = 0;
  if (r4 < LIMIAR_LINHA) r4 = 0;
  if (r5 < LIMIAR_LINHA) r5 = 0;
  
  // LÓGICA DA VOLTA 2 (volta das boxes)
  if (voltas == 2) {
    unsigned long tempoDecorridoNestaVolta = millis() - tempoUltimaMeta;
    unsigned long tempoDaVolta1 = temposVolta[1];  // Tempo da primeira volta
    
    // Calcula quando deve ativar a deteção da bifurcação para as boxes
    long tempoParaAtivar = tempoDaVolta1 - 3000;  // 3 segundos antes do fim esperado
    
    // Se ainda está longe da bifurcação, ignora o sensor S5 (direita)
    if (tempoDaVolta1 > 0 && tempoDecorridoNestaVolta < tempoParaAtivar) {
      r5 = 0;  // Desativa temporariamente sensor direito
    }
  } else {
    // Voltas 1 e 3: não há boxes, ignora sempre a direita
    r5 = 0;
  }
  
  // CÁLCULO DO PID (seguidor de linha)
  // Calcula a posição ponderada da linha usando os sensores
  // Valores negativos = linha à esquerda, positivos = linha à direita
  long num = (r1 * -2500) + (r2 * -1000) + (r3 * 0) + (r4 * 1000) + (r5 * 2500);
  long den = r1 + r2 + r3 + r4 + r5;  // Soma total das leituras
  
  // Se nenhum sensor vê a linha (den = 0), robot perdeu a linha
  if (den == 0) {
    // Continua na direção do último erro conhecido
    if (erroAnterior > 0)
      controlarMotores(vBase, -vBase);  // Gira à direita
    else
      controlarMotores(-vBase, vBase);  // Gira à esquerda
    return;  // Salta o resto do loop
  }
  
  // Calcula o erro (posição da linha relativa ao centro)
  float erro = (float)num / den;
  
  // Componente Proporcional: correção proporcional ao erro atual
  float P = erro * Kp;
  
  // Componente Derivativa: previne oscilações (baseado na taxa de variação)
  float D = (erro - erroAnterior) * Kd;
  
  // Correção total a aplicar aos motores
  int correcao = (int)(P + D);
  erroAnterior = erro;  // Guarda o erro para a próxima iteração
  
  // Calcula a velocidade de cada motor aplicando a correção
  // Erro positivo (linha à direita) -> aumenta motor esquerdo, diminui direito
  int motorEsq = constrain(vBase + correcao, -255, 255);
  int motorDir = constrain(vBase - correcao, -255, 255);
  
  // Envia os comandos aos motores
  controlarMotores(motorEsq, motorDir);
}

void verificarRegrasCompeticao(long r1, long r5, long r3, long r4, long r2) {
  unsigned long agora = millis();  // Timestamp atual
  
  // Ignora deteções nos primeiros 4 segundos (evita falsos positivos no arranque)
  if (agora - tempoInicioCorrida < 4000) return;
  
  // Deteção da META: múltiplas combinações de sensores que indicam linha perpendicular
  bool ehMeta = (r1 > 800 && r5 > 800 ||           // Ambos extremos
                 r1 > 800 && r4 > 800 ||           // Esquerda e direita interior
                 r2 > 800 && r5 > 800 ||           // Esquerda interior e direita extrema
                 r1>800 && r2 > 800 && r3 > 800 && r4 > 800 ||  // Quatro sensores
                 r2 > 800 && r3 > 800 && r4 > 800 && r5 > 800 || // Quatro sensores direita
                 r2 > 800 && r4 > 800 ||           // Dois interiores
                 r1 > 800 && r2 > 800 && r3 > 800 || // Três esquerdos
                 r3 > 800 && r4 > 800 && r5 >800);   // Três direitos
  
  // Deteção da BIFURCAÇÃO (entrada das boxes): extremos veem linha, centro não
  bool ehBifurcacao = (r1 > 600 && r3 < 400 && r5 > 600 || r1 < 400 && r2 > 600 && r3 < 400 && r4 > 600 && r5 > 600);
  
  // --- 1. LÓGICA DA META E TEMPOS ---
  if (ehMeta) {
    // Verifica se passou tempo suficiente desde a última deteção (evita múltiplas contagens)
    // 18 segundos entre voltas + mínimo 10 segundos de corrida
    if ((agora - tempoUltimaMeta > 16000) && (agora - tempoInicioCorrida > 10000)) {
      
      // Regista o tempo desta volta (se ainda não terminou as 3 voltas)
      if (voltas <= 3) {
        temposVolta[voltas] = agora - tempoUltimaMeta;
      }
      
      voltas++;  // Incrementa contador de voltas
      controlarMotores(70,50);  // Abranda momentaneamente
      delay(150);
      controlarMotores(0,0);              
      
      // LED azul a piscar 3 vezes (indicação visual de passagem pela meta)
      for(int k=0; k<3; k++){
        setCor(0, 0, 255);  // Azul
        delay(100);
        setCor(0, 0, 0);    // Apagado
        delay(100);
      }
      
      tempoUltimaMeta = agora;  // Atualiza timestamp da última meta
      atualizarOledVoltas();    // Mostra número da volta atual
      delay(100);               // Pequena pausa para estabilizar leitura
      u8g2.clear();             // Limpa display
      
      if (voltas <= 3) {
        // Recuperação pós-meta: acelera novamente
        controlarMotores(200, 200);
        delay(50);
      } else {
       //SE CHEGOU AQUI, TEM DE PARAR
     //PARAGEM IMEDIATA (META FINAL)
        // 1. Bloqueia logo o estado para o loop não interferir
        estadoCorrida = 2; 
        digitalWrite(pinoBrakeA, HIGH);
        digitalWrite(pinoBrakeB, HIGH);
        
        return;
      }
    }
  } else {
    // Durante a corrida normal (não está na meta): LED azul
    if (estadoCorrida == 1) setCor(0, 0, 255);
  }
  
  //2. PIT STOP (BOXES)
  if (ehBifurcacao) {
    // Só entra nas boxes na volta 2 E após 18 segundos de corrida
    if (voltas != 2 || (agora - tempoInicioCorrida < 18000)) return;
    
    // Só entra uma vez nas boxes
    if (!jaParouNaBox) {
      setCor(255, 255, 0);  // LED amarelo = entrando nas boxes
      controlarMotores(210, 110);  // Vira à direita (entra na bifurcação)
      delay(100);
      
      unsigned long inicioEntrada = millis();
      
      // Loop de condução dentro da box durante 3.5 segundos
      while(millis() - inicioEntrada < 3500) {
        // Relê os sensores para seguir a linha dentro da box
        long r1 = 1023 - analogRead(pinoS1);
        long r2 = 1023 - analogRead(pinoS2);
        long r3 = 1023 - analogRead(pinoS3);
        long r4 = 1023 - analogRead(pinoS4);
        long r5 = 1023 - analogRead(pinoS5);
        
        // Cálculo simplificado do erro (pesos menores)
        long n = (r1 * -2000) + (r2 * -1000) + (r3 * 0) + (r4 * 1000) + (r5 * 2000);
        long d = r1 + r2 + r3 + r4 + r5;
        
        if (d > 0) {
          float erroPit = (float)n / d;
          int corr = (int)(erroPit * Kp);  // Aplica apenas componente P
          controlarMotores(100 + corr, 100 - corr);  // Velocidade reduzida
        } else {
          break;  // Perdeu a linha, sai do loop
        }
      }
      
      // PARAGEM NAS BOXES
      controlarMotores(0,0);  // Para completamente
      
      // Mostra "BOXES" no OLED durante 5 segundos com LED laranja
      for(int i = 0; i<5; i++){
        setCor(255, 140, 0);  // Laranja = parado nas boxes
        
       u8g2.firstPage();
        do {
          u8g2.setFont(u8g2_font_ncenB24_tr); // Fonte maior para o número
          u8g2.setCursor(55, 45);             // Centraliza o número
          u8g2.print(i+1);                      // Mostra o valor de 'i' (5, 4, 3, 2, 1)
        } while ( u8g2.nextPage() );
        delay(1000);  // 1 segundo x 5 = 5 segundos total
      }
      
      jaParouNaBox = true;  // Marca que já passou pelas boxes
      
      // SAÍDA DAS BOXES
      setCor(0, 0, 255);  // Volta ao azul (cor de corrida)
      delay(210);
      
      // Regista o tempo desta volta (incluindo pit stop)
      temposVolta[voltas] = millis() - tempoUltimaMeta;
      tempoUltimaMeta = millis();
      voltas++;  // Incrementa para volta 3
      
      atualizarOledVoltas();  // Atualiza display
      u8g2.clear();           // Limpa mensagem "BOXES"
    }
  }
}

// Função auxiliar: desenha texto simples no OLED
void desenharTexto(const char* texto) {
  u8g2.firstPage();
  do {
    u8g2.setFont(u8g2_font_ncenB08_tr);  // Fonte pequena
    u8g2.drawStr(10, 20, texto);         // Posição (x=10, y=20)
  } while ( u8g2.nextPage() );
}

// Atualiza o OLED com o número da volta atual
void atualizarOledVoltas() {
  u8g2.firstPage();
  do {
    u8g2.setFont(u8g2_font_ncenB14_tr);  // Fonte grande
    u8g2.setCursor(20, 40);
    u8g2.print("Volta ");
    
    // Mostra no máximo "Volta 3" mesmo se voltas > 3
    int vMostrada = (voltas > 3) ? 3 : voltas;
    u8g2.print(vMostrada);
  } while ( u8g2.nextPage() );
}

// Mostra o resumo final com os tempos de cada volta
void mostrarResumoFinal() {
  u8g2.firstPage();
  do {
    u8g2.setFont(u8g2_font_ncenB08_tr);
    u8g2.drawStr(40, 10, "RESUMO");  // Título
    
    // Tempo da volta 1
    u8g2.setCursor(0, 25);
    u8g2.print("V1: ");
    u8g2.print(temposVolta[1]/1000.0, 1);  // Converte ms para segundos, 1 casa decimal
    u8g2.print("s");
    
    // Tempo da volta 2
    u8g2.setCursor(0, 37);
    u8g2.print("V2: ");
    u8g2.print(temposVolta[2]/1000.0, 1);
    u8g2.print("s");
    
    // Tempo da volta 3
    u8g2.setCursor(0, 49);
    u8g2.print("V3: ");
    u8g2.print(temposVolta[3]/1000.0, 1);
    u8g2.print("s");
    
    // Tempo total (soma das 3 voltas)
    unsigned long total = temposVolta[1] + temposVolta[2] + temposVolta[3];
    u8g2.setCursor(65, 37);
    u8g2.print("T: ");
    u8g2.print(total/1000.0, 1);
  } while ( u8g2.nextPage() );
}

// Define a cor do LED RGB
void setCor(int r, int g, int b) {
  analogWrite(pinRed, r);    // Componente vermelho (0-255)
  analogWrite(pinGreen, g);  // Componente verde (0-255)
  analogWrite(pinBlue, b);   // Componente azul (0-255)
}

// Controla o motor A com inversão se configurado
void controlarMotorA(int v) {
  bool d = !INVERTER_MOTOR_A;  // Define direção base
  if(v<0){          // Se velocidade negativa
    d=!d;           // Inverte direção
    v=-v;           // Torna velocidade positiva
  }
  digitalWrite(pinoDirA, d);      // Define direção
  analogWrite(pinoPwmA, v);       // Define velocidade
  digitalWrite(pinoBrakeA, v==0); // Ativa travão se v=0
}

// Controla o motor B com inversão se configurado
void controlarMotorB(int v) {
  bool d = !INVERTER_MOTOR_B;  // Define direção base
  if(v<0){          // Se velocidade negativa
    d=!d;           // Inverte direção
    v=-v;           // Torna velocidade positiva
  }
  digitalWrite(pinoDirB, d);      // Define direção
  analogWrite(pinoPwmB, v);       // Define velocidade
  digitalWrite(pinoBrakeB, v==0); // Ativa travão se v=0
}

// Controla ambos os motores simultaneamente
void controlarMotores(int e, int d) {
  controlarMotorA(e);  // Motor esquerdo
  controlarMotorB(d);  // Motor direito
}
