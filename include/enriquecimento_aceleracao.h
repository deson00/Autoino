// Aritmetica inteira. tps_dot fica em TPS% por segundo, a mesma unidade de
// antes: (delta de TPS) / (intervalo em segundos) vira (delta * 1000) /
// (intervalo em ms), sem ponto flutuante.

// ACELERACAO_SIMPLES (so nas Nano, pelo platformio.ini): mantem o
// comportamento antigo, em que cada disparo recalcula o enriquecimento e
// qualquer queda acima da mudanca minima o cancela. A retencao abaixo custa
// ~70 bytes de flash e a Nano tinha 18 livres - mesma situacao da telemetria
// V3 (TELEMETRIA_SEM_V3). Quando sobrar flash na Nano, basta tirar a flag.
#if !ACELERACAO_SIMPLES
// Quanto o TPS precisa cair, em pontos percentuais abaixo do pico da pisada,
// para o enriquecimento ser cancelado. Antes qualquer queda acima da mudanca
// minima (3% em 100 ms, com o padrao de 30 %/s) zerava o enriquecimento - o pe
// acomodando no pedal ou o ruido do TPS cortavam a pisada no meio, com o MAP
// ja em carga. Tirar o pe de verdade cai dezenas de pontos e segue cancelando.
#define QUEDA_TPS_CANCELA_ACELERACAO 10

// Maior TPS desde que o enriquecimento atual comecou.
static byte tps_pico_aceleracao = 0; // valor_tps ja vem limitado a 0-100
#endif

void calcula_enriquecimento_aceleracao(unsigned long tempo_pulso) {
 // Calcula a taxa de mudança do TPS (TPSDot)
          if (micros() - tempo_anterior_aceleracao >= (unsigned long)intervalo_tempo_aceleracao * 1000) {

              // So atua dentro da faixa de RPM configurada na tela. Fora
              // dela, zera qualquer enriquecimento pendente em vez de deixar
              // um valor de quando ainda estava dentro da faixa - por
              // exemplo, evita ficar enriquecendo perto da marcha lenta,
              // onde uma variacao pequena do TPS pode brigar com o controle
              // de marcha lenta.
              if (rpm < rpm_minimo_enriquecimento || rpm > rpm_maximo_enriquecimento) {
                  incremento_aceleracao = 0;
                  decremento_desaceleracao = 0;
                  tps_anterior = valor_tps;
                  tempo_anterior_aceleracao = micros();
                  return;
              }

              // TPS% por segundo, em inteiro
              int32_t tps_dot = 0;
              if (intervalo_tempo_aceleracao > 0) {
                tps_dot = ((int32_t)(valor_tps - tps_anterior) * 1000L) / (int32_t)intervalo_tempo_aceleracao;
              }

#if !ACELERACAO_SIMPLES
              if (incremento_aceleracao == 0 || valor_tps > tps_pico_aceleracao) {
                  tps_pico_aceleracao = (byte)valor_tps;
              }
#endif

              // Verifica se está ocorrendo uma aceleração ou desaceleração
              if (tps_dot > tps_mudanca_minima) {
                  // Interpolação linear para o enriquecimento de aceleração
                  bool ponto_encontrado = false;
                  for (int i = 0; i < 4; i++) {
                      if (tps_dot <= tps_dot_escala[i+1]) {
                          // Calcula a interpolação linear
                          int32_t faixa_tps_dot = (int32_t)tps_dot_escala[i+1] - tps_dot_escala[i];
                          int32_t faixa_enriquecimento = (int32_t)enriquecimento_aceleracao[i+1] - enriquecimento_aceleracao[i];
                          if (faixa_tps_dot <= 0) {
                            tps_dot_porcentagem_aceleracao = enriquecimento_aceleracao[i+1];
                          } else {
                            int32_t numerador = (tps_dot - tps_dot_escala[i]) * faixa_enriquecimento;
                            tps_dot_porcentagem_aceleracao = (int)(enriquecimento_aceleracao[i] + (numerador / faixa_tps_dot));
                          }
                          ponto_encontrado = true;
                          break;
                      }
                  }
                  if (!ponto_encontrado) {
                      // tps_dot passou do ultimo ponto da curva (ex.: um
                      // chute de acelerador mais brusco que o topo
                      // configurado) - usa o valor maximo da curva em vez de
                      // ler uma posicao fora dos limites do vetor.
                      tps_dot_porcentagem_aceleracao = enriquecimento_aceleracao[4];
                  }
                  unsigned long novo_incremento = (tempo_pulso * (unsigned long)tps_dot_porcentagem_aceleracao + 50UL) / 100UL;
#if !ACELERACAO_SIMPLES
                  // Fica com o maior. Uma pisada rapida costuma terminar com
                  // um segundo degrau pequeno do pedal 100 ms depois; antes
                  // ele recalculava e trocava o enriquecimento grande pelo
                  // pequeno (6,6 ms -> 1,8 ms no log da ranger de 08/12) bem
                  // quando o MAP ja estava em carga. O degrau pequeno ainda
                  // renova a duracao, que conta a partir da ultima mudanca.
                  if (novo_incremento > incremento_aceleracao)
#endif
                  incremento_aceleracao = novo_incremento;
                  decremento_desaceleracao = 0;
                  tempo_ultima_mudanca = micros();
              } else if (tps_dot < -tps_mudanca_minima
#if !ACELERACAO_SIMPLES
                         // Sem enriquecimento ativo, e a desaceleracao de
                         // sempre. Com ele ativo, so cancela se o pe realmente
                         // saiu (queda de QUEDA_TPS_CANCELA_ACELERACAO pontos
                         // desde o pico); uma queda pequena e ignorada e o
                         // enriquecimento segue ate acabar a duracao.
                         && (incremento_aceleracao == 0 ||
                             valor_tps + QUEDA_TPS_CANCELA_ACELERACAO <= tps_pico_aceleracao)
#endif
                         ) {
                  incremento_aceleracao = 0;
                  // Usa o valor configurado na tela ("Enriquecimento na
                  // desaceleracao (%)") em vez da variavel que nunca era
                  // preenchida - antes o corte na desaceleracao nunca
                  // acontecia de verdade, independente do que a tela dizia.
                  decremento_desaceleracao = (tempo_pulso * (unsigned long)enriquecimento_desaceleracao + 50UL) / 100UL;
                  tempo_ultima_mudanca = micros();
              }

              // Reseta os valores após a duração do enriquecimento
              if (micros() - tempo_ultima_mudanca >= (unsigned long)duracao_enriquecimento * 1000) {
                  incremento_aceleracao = 0;
                  decremento_desaceleracao = 0;
              }

              // Atualiza o valor anterior do TPS e o tempo de leitura
              tps_anterior = valor_tps;
              tempo_anterior_aceleracao = micros();
          }
}
