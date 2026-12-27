// Bluetooth del modo celular (app BLE Controller): el robot se anuncia como BLE y recibe textos.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { CEL_CONECTADO = 1, CEL_DESCONECTADO, CEL_TEXTO } cel_tipo_t;

typedef struct {
    uint8_t tipo;      // cel_tipo_t
    char texto[24];    // solo con CEL_TEXTO: el comando, terminado en 0
} cel_evento_t;

// Lee de la flash el modo guardado: true = celular, false = mando PS4.
bool modo_celular_guardado(void);

// Prepara y enciende el Bluetooth del modo celular. Se llama una vez, desde app_main,
// despues de btstack_init(). 'al_estar_listo' se llama cuando el Bluetooth ya funciona.
void celular_iniciar(const char* nombre, void (*al_estar_listo)(void));

// --- Desde el sketch (otra tarea) ---
bool celular_leer(cel_evento_t* evento);   // false = no hay nada pendiente
bool celular_se_perdio_algo(void);         // true = se lleno la cola: hay que parar
void celular_desconectar(void);            // echa al celular conectado

#ifdef __cplusplus
}
#endif
