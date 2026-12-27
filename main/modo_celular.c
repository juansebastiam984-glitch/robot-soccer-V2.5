// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 juansebastiam984-glitch
//
// Modo celular: mismo servicio BLE que el robot V1 (Nordic UART), hecho con BTstack, que es el
// Bluetooth que ya usa Bluepad32. Los dos modos no funcionan a la vez: se elige al arrancar.

#include "modo_celular.h"

#include <string.h>

#include <btstack.h>
#include <esp_bt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <nvs.h>
#include <nvs_flash.h>

// 6E40000x-B5A3-F393-E0A9-E50E24DCCA9E
static const uint8_t UUID_SERVICIO[16] = {0x6E, 0x40, 0x00, 0x01, 0xB5, 0xA3, 0xF3, 0x93,
                                          0xE0, 0xA9, 0xE5, 0x0E, 0x24, 0xDC, 0xCA, 0x9E};
static const uint8_t UUID_RX[16] = {0x6E, 0x40, 0x00, 0x02, 0xB5, 0xA3, 0xF3, 0x93,
                                    0xE0, 0xA9, 0xE5, 0x0E, 0x24, 0xDC, 0xCA, 0x9E};
static const uint8_t UUID_TX[16] = {0x6E, 0x40, 0x00, 0x03, 0xB5, 0xA3, 0xF3, 0x93,
                                    0xE0, 0xA9, 0xE5, 0x0E, 0x24, 0xDC, 0xCA, 0x9E};

static QueueHandle_t cola;
static volatile bool perdido = false;
static hci_con_handle_t conexion = HCI_CON_HANDLE_INVALID;   // solo la toca la tarea de BTstack
static uint16_t handle_rx;
static uint8_t anuncio[31];
static uint8_t anuncio_len;
static void (*avisar_listo)(void);
static bool ya_listo = false;
static btstack_packet_callback_registration_t registro_hci;
static btstack_context_callback_registration_t pedido_desconectar;

bool modo_celular_guardado(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    nvs_handle_t h;
    uint8_t v = 0;   // sin nada guardado: modo PS4
    if (nvs_open("modo", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, "celular", &v) != ESP_OK) v = 0;
        nvs_close(h);
    }
    return v == 1;
}

// ---------- Tarea de BTstack ----------

static void encolar(uint8_t tipo, const uint8_t* datos, uint16_t len) {
    cel_evento_t e;
    memset(&e, 0, sizeof(e));
    e.tipo = tipo;
    if (datos) {
        if (len > sizeof(e.texto) - 1) len = sizeof(e.texto) - 1;
        memcpy(e.texto, datos, len);
    }
    if (xQueueSendToBack(cola, &e, 0) != pdTRUE) perdido = true;
}

static uint16_t al_leer(hci_con_handle_t con, uint16_t handle, uint16_t offset, uint8_t* buffer, uint16_t size) {
    UNUSED(con); UNUSED(handle); UNUSED(offset); UNUSED(buffer); UNUSED(size);
    return 0;
}

static int al_escribir(hci_con_handle_t con, uint16_t handle, uint16_t modo, uint16_t offset, uint8_t* buffer,
                       uint16_t size) {
    UNUSED(con);
    // Solo mensajes cortos enteros; lo demas (por ejemplo activar notificaciones) se acepta y se ignora.
    if (handle == handle_rx && modo == ATT_TRANSACTION_MODE_NONE && offset == 0 && size > 0)
        encolar(CEL_TEXTO, buffer, size);
    return 0;
}

static void al_evento(uint8_t tipo, uint16_t canal, uint8_t* p, uint16_t size) {
    UNUSED(canal); UNUSED(size);
    if (tipo != HCI_EVENT_PACKET) return;

    switch (hci_event_packet_get_type(p)) {
        case BTSTACK_EVENT_STATE:
            if (btstack_event_state_get_state(p) == HCI_STATE_WORKING && !ya_listo) {
                ya_listo = true;
                esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_P9);
                esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9);
                avisar_listo();
            }
            break;

        case HCI_EVENT_LE_META:
            if (hci_event_le_meta_get_subevent_code(p) != HCI_SUBEVENT_LE_CONNECTION_COMPLETE) break;
            if (hci_subevent_le_connection_complete_get_status(p) != ERROR_CODE_SUCCESS) break;
            conexion = hci_subevent_le_connection_complete_get_connection_handle(p);
            // Pide 15-30 ms entre mensajes y dar la conexion por perdida tras 1 s sin senal:
            // si el celular se aleja o se apaga, el robot para enseguida.
            gap_request_connection_parameter_update(conexion, 12, 24, 0, 100);
            encolar(CEL_CONECTADO, NULL, 0);
            break;

        case HCI_EVENT_DISCONNECTION_COMPLETE:
            if (hci_event_disconnection_complete_get_connection_handle(p) != conexion) break;
            conexion = HCI_CON_HANDLE_INVALID;
            encolar(CEL_DESCONECTADO, NULL, 0);
            // BTstack vuelve a anunciarse solo.
            break;

        default:
            break;
    }
}

static void hacer_desconexion(void* nada) {
    UNUSED(nada);
    if (conexion != HCI_CON_HANDLE_INVALID) gap_disconnect(conexion);
}

void celular_iniciar(const char* nombre, void (*al_estar_listo)(void)) {
    avisar_listo = al_estar_listo;
    cola = xQueueCreate(32, sizeof(cel_evento_t));

    // Anuncio: banderas (3) + servicio (18) + nombre (hasta 10) = 31 bytes, el maximo.
    uint8_t largo = strlen(nombre);
    if (largo > 8) largo = 8;
    uint8_t i = 0;
    anuncio[i++] = 2;
    anuncio[i++] = BLUETOOTH_DATA_TYPE_FLAGS;
    anuncio[i++] = 0x06;   // visible, solo BLE
    anuncio[i++] = 17;
    anuncio[i++] = BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS;
    reverse_128(UUID_SERVICIO, &anuncio[i]);
    i += 16;
    anuncio[i++] = largo + 1;
    anuncio[i++] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
    memcpy(&anuncio[i], nombre, largo);
    anuncio_len = i + largo;

    l2cap_init();
    sm_init();

    att_db_util_init();
    att_db_util_add_service_uuid16(ORG_BLUETOOTH_SERVICE_GENERIC_ACCESS);
    att_db_util_add_characteristic_uuid16(ORG_BLUETOOTH_CHARACTERISTIC_GAP_DEVICE_NAME, ATT_PROPERTY_READ,
                                          ATT_SECURITY_NONE, ATT_SECURITY_NONE, (uint8_t*)nombre, largo);
    att_db_util_add_service_uuid128(UUID_SERVICIO);
    att_db_util_add_characteristic_uuid128(UUID_TX, ATT_PROPERTY_NOTIFY | ATT_PROPERTY_DYNAMIC, ATT_SECURITY_NONE,
                                           ATT_SECURITY_NONE, NULL, 0);
    handle_rx = att_db_util_add_characteristic_uuid128(UUID_RX, ATT_PROPERTY_WRITE | ATT_PROPERTY_DYNAMIC,
                                                       ATT_SECURITY_NONE, ATT_SECURITY_NONE, NULL, 0);
    att_server_init(att_db_util_get_address(), al_leer, al_escribir);

    registro_hci.callback = al_evento;
    hci_add_event_handler(&registro_hci);

    bd_addr_t sin_direccion = {0};
    gap_advertisements_set_params(0x30, 0x30, 0, 0, sin_direccion, 0x07, 0x00);
    gap_advertisements_set_data(anuncio_len, anuncio);
    gap_advertisements_enable(1);

    hci_power_control(HCI_POWER_ON);
}

// ---------- Tarea del sketch ----------

bool celular_leer(cel_evento_t* evento) {
    return cola && xQueueReceive(cola, evento, 0) == pdTRUE;
}

bool celular_se_perdio_algo(void) {
    if (!perdido) return false;
    perdido = false;
    return true;
}

void celular_desconectar(void) {
    pedido_desconectar.callback = hacer_desconexion;
    pedido_desconectar.context = NULL;
    btstack_run_loop_execute_on_main_thread(&pedido_desconectar);
}
