#!/bin/bash
# Prueba en el PC la memoria de rumbo con el codigo real de main/sketch.cpp y un robot simulado.
set -e
S="$(dirname "$0")/../main/sketch.cpp"; T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
funcion() { sed -n "/^$1(/,/^}/p" "$S"; }
{
cat <<'C'
#include <cmath>
#include <cstdio>
#include <cstdlib>
template <class A, class B, class C> float constrain(A x, B a, C b) { return x < a ? a : x > b ? b : x; }
bool rumboActivo = true, mpuListo = true, giroCalibrado = true, primeraLectura = false, corrigiendo = false;
float anguloZ = 0, velAngularFiltrada = 0;
C
grep -E '^const (float|int) (KP|KI|KD|FILTRO_GIRO|CORRECCION_PASO_MAX|INTEGRAL_MAX_PWM|LIMITE_ERROR_INTEGRAL|MEMORIA_PASO_PWM|ZONA_MUERTA_RUMBO|DESVIO_MAXIMO) ' "$S"
grep -E '^(float (rumboObjetivo|memoriaIntegral|memoriaInicio)|int direccionActual)' "$S"
funcion 'float diferenciaAngular'; funcion 'void fijarRumbo'; funcion 'void corregirRumbo'
cat <<'C'
// Un tramo recto. desnivel = PWM que hay que compensar. torcido != 0: ruedas bloqueadas con ese error fijo.
void tramo(float seg, float desnivel, float torcido) {
  float vel = 0;
  fijarRumbo();
  if (torcido != 0) anguloZ -= torcido;
  for (int i = 0; i < seg * 50; i++) {
    if (torcido == 0) vel += 0.15f * (3 * (correccion - desnivel) - vel);
    anguloZ += vel * 0.02f;
    velAngularFiltrada += FILTRO_GIRO * (vel - velAngularFiltrada);
    corregirRumbo(velAngularFiltrada, 0.02f);
  }
}
void revisar(bool bien, const char* que) {
  printf("%s %s (memoria %.1f PWM)\n", bien ? "BIEN " : "FALLO", que, KI * memoriaIntegral[0]);
  if (!bien) exit(1);
}
int main() {
  for (int i = 0; i < 20; i++) tramo(2, 25, 0);
  float aprendido = KI * memoriaIntegral[0];
  revisar(fabsf(aprendido - 25) < 3, "aprende un desnivel de 25 en 20 tramos de 2 s");
  tramo(5, 25, 10);
  revisar(fabsf(KI * memoriaIntegral[0] - aprendido) <= 5.01f, "un empujon torcido de 5 s la mueve 5 como mucho");
  for (int i = 0; i < 6; i++) tramo(2, 25, 0);
  revisar(fabsf(KI * memoriaIntegral[0] - 25) < 3, "se recupera en 6 tramos libres");
}
C
} > "$T/p.cpp"
g++ -o "$T/p" "$T/p.cpp"
"$T/p"
