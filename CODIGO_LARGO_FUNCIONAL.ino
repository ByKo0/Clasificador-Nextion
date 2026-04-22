/**
 * ============================================================================
 * DETECTOR DE CAJAS + NEXTION + RELÉ + CONTADORES
 * XIAO ESP32S3 Sense + Edge Impulse (FOMO)
 * ============================================================================
 *
 * Nextion:
 *   t0 = estado superior
 *   t1 = Amarillo
 *   t2 = Azul
 *   t3 = Naranja
 *   t4 = Verde
 *   b2 = Encender
 *   b1 = Apagar
 *
 * Botones:
 *   ID 2 -> ENCENDER
 *   ID 1 -> APAGAR
 *
 * Funcionamiento:
 *   - Al presionar ENCENDER:
 *       * enciende el relé
 *       * inicializa cámara
 *       * aplica ajustes
 *       * hace warmup
 *       * arranca detección
 *   - Al presionar APAGAR:
 *       * apaga el relé
 *       * detiene detección
 *       * apaga cámara
 *
 * Conteo:
 *   - Cuenta una sola vez por objeto
 *   - No suma muchas veces mientras la misma caja siga visible
 * ============================================================================
 */

#include <Arduino.h>
#include <Detector_Cajas_XIAO2_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include <ESP32Servo.h>

// ============================================================================
// NEXTION + RELÉ + SERVO
// ============================================================================
HardwareSerial NextionSerial(1);

#define NEXTION_RX   44
#define NEXTION_TX   43
#define NEXTION_BAUD 9600
#define RELAY_PIN    6
#define SERVO_PIN    D9   // D9 = GPIO8 en la XIAO ESP32S3 Sense

// ============================================================================
// CONFIGURACIÓN AJUSTABLE
// ============================================================================
float CONFIDENCE_THRESHOLD = 0.60;   // confianza mínima
int CAMERA_BRIGHTNESS = 0;           // -2 a 2
int CAMERA_SATURATION = 0;           // -2 a 2
int CAMERA_EXPOSURE = 0;             // 0 = auto, 1..1200 = manual
int DELAY_ENTRE_DETECCIONES = 250;   // ms entre inferencias

// Confirmación para evitar falsos positivos
const int FRAMES_CONFIRMACION = 2;

// Tiempo sin detección antes de liberar el conteo del siguiente objeto
const unsigned long TIEMPO_SALIDA_OBJETO_MS = 700;

// ============================================================================
// CONFIGURACIÓN DE PINES - XIAO ESP32S3 SENSE (OV2640)
// ============================================================================
#define PWDN_GPIO_NUM    -1
#define RESET_GPIO_NUM   -1
#define XCLK_GPIO_NUM    10
#define SIOD_GPIO_NUM    40
#define SIOC_GPIO_NUM    39
#define Y9_GPIO_NUM      48
#define Y8_GPIO_NUM      11
#define Y7_GPIO_NUM      12
#define Y6_GPIO_NUM      14
#define Y5_GPIO_NUM      16
#define Y4_GPIO_NUM      18
#define Y3_GPIO_NUM      17
#define Y2_GPIO_NUM      15
#define VSYNC_GPIO_NUM   38
#define HREF_GPIO_NUM    47
#define PCLK_GPIO_NUM    13

// ============================================================================
// CONSTANTES INTERNAS
// ============================================================================
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS   320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS   240
#define EI_CAMERA_FRAME_BYTE_SIZE         3

static bool debug_nn = false;

// ============================================================================
// VARIABLES GLOBALES
// ============================================================================
static bool is_initialised = false;
static bool sistemaActivo = false;

Servo miServo;

const int stopPulse    = 1500;  // detener
const int forwardPulse = 1600;  // avanzar
const int reversePulse = 1300;  // regresar

uint8_t *snapshot_buf = nullptr;
static unsigned long ultimoTiempoInferencia = 0;
static unsigned long ultimoTiempoDeteccionValida = 0;

// Contadores
int contadorAmarillo = 0;
int contadorAzul = 0;
int contadorVerde = 0;
int contadorNaranja = 0;

// Control de conteo por objeto
bool objetoYaContado = false;
String colorCandidato = "";
int conteoConfirmacion = 0;

// Buffer para comandos serial
static char serial_buf[32];
static uint8_t serial_buf_pos = 0;

// ============================================================================
// CONFIGURACIÓN DE LA CÁMARA
// ============================================================================
static camera_config_t camera_config = {
    .pin_pwdn     = PWDN_GPIO_NUM,
    .pin_reset    = RESET_GPIO_NUM,
    .pin_xclk     = XCLK_GPIO_NUM,
    .pin_sscb_sda = SIOD_GPIO_NUM,
    .pin_sscb_scl = SIOC_GPIO_NUM,
    .pin_d7       = Y9_GPIO_NUM,
    .pin_d6       = Y8_GPIO_NUM,
    .pin_d5       = Y7_GPIO_NUM,
    .pin_d4       = Y6_GPIO_NUM,
    .pin_d3       = Y5_GPIO_NUM,
    .pin_d2       = Y4_GPIO_NUM,
    .pin_d1       = Y3_GPIO_NUM,
    .pin_d0       = Y2_GPIO_NUM,
    .pin_vsync    = VSYNC_GPIO_NUM,
    .pin_href     = HREF_GPIO_NUM,
    .pin_pclk     = PCLK_GPIO_NUM,
    .xclk_freq_hz = 20000000,
    .ledc_timer   = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,
    .pixel_format = PIXFORMAT_JPEG,
    .frame_size   = FRAMESIZE_QVGA,
    .jpeg_quality = 12,
    .fb_count     = 1,
    .fb_location  = CAMERA_FB_IN_PSRAM,
    .grab_mode    = CAMERA_GRAB_WHEN_EMPTY,
};

// ============================================================================
// DECLARACIONES
// ============================================================================
bool ei_camera_init(void);
void ei_camera_deinit(void);
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf);
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr);

void aplicar_ajustes_camara(void);
void procesar_comando_serial(void);
void mostrar_ayuda_serial(void);
void mostrar_config_actual(void);

void nextionEnd();
void limpiarBufferNextion();
void nextionCmd(const String& cmd);
void nextionSetText(const char* obj, const String& txt);
void mostrarEstadoSuperior(const String& texto);
void actualizarContadoresNextion();
void limpiarPantallaNextion();
void procesarNextion();

void arrancarSistema();
void detenerSistema();
void warmupCamara(int frames);

void ejecutarDeteccion(void);
void resetConteoObjeto(void);
void registrarColor(String color, float confianza);
bool esColorContable(const String& labelOriginal, String& colorNormalizado);
void activarServoAmarillo();

// ============================================================================
// FUNCIONES NEXTION
// ============================================================================
void nextionEnd() {
    NextionSerial.write(0xFF);
    NextionSerial.write(0xFF);
    NextionSerial.write(0xFF);
}

void limpiarBufferNextion() {
    while (NextionSerial.available()) {
        NextionSerial.read();
    }
}

void nextionCmd(const String& cmd) {
    NextionSerial.print(cmd);
    nextionEnd();

    Serial.print("Enviado -> ");
    Serial.println(cmd);
}

void nextionSetText(const char* obj, const String& txt) {
    String safe = txt;
    safe.replace("\"", "'");
    nextionCmd(String(obj) + ".txt=\"" + safe + "\"");
}

void mostrarEstadoSuperior(const String& texto) {
    nextionSetText("t0", texto);
}

void actualizarContadoresNextion() {
    nextionSetText("t1", String(contadorAmarillo));
    nextionSetText("t2", String(contadorAzul));
    nextionSetText("t3", String(contadorNaranja));
    nextionSetText("t4", String(contadorVerde));
}

void limpiarPantallaNextion() {
    mostrarEstadoSuperior("ESPERANDO...");
    actualizarContadoresNextion();
}

// ============================================================================
// CONTROL DE CONTEO
// ============================================================================
void resetConteoObjeto(void) {
    objetoYaContado = false;
    colorCandidato = "";
    conteoConfirmacion = 0;
}

bool esColorContable(const String& labelOriginal, String& colorNormalizado) {
    String s = labelOriginal;
    s.toLowerCase();

    if (s == "amarillo") {
        colorNormalizado = "Amarillo";
        return true;
    }
    if (s == "azul") {
        colorNormalizado = "Azul";
        return true;
    }
    if (s == "verde") {
        colorNormalizado = "Verde";
        return true;
    }
    if (s == "naranja" || s == "anaranjado") {
        colorNormalizado = "Naranja";
        return true;
    }

    return false;
}

void registrarColor(String color, float confianza) {
    int porcentaje = (int)(confianza * 100.0f);

    if (color == "Amarillo") {
        contadorAmarillo++;
    }
    else if (color == "Azul") {
        contadorAzul++;
    }
    else if (color == "Verde") {
        contadorVerde++;
        activarServoAmarillo();
    }
    else if (color == "Naranja") {
        contadorNaranja++;
    }
    else {
        return;
    }

    actualizarContadoresNextion();
    mostrarEstadoSuperior(color + " " + String(porcentaje) + "%");

    Serial.print(">>> CONTADO: ");
    Serial.print(color);
    Serial.print(" (");
    Serial.print(porcentaje);
    Serial.println("%)");

    Serial.print("Contadores -> A:");
    Serial.print(contadorAmarillo);
    Serial.print(" Az:");
    Serial.print(contadorAzul);
    Serial.print(" N:");
    Serial.print(contadorNaranja);
    Serial.print(" V:");
    Serial.println(contadorVerde);
}

// ============================================================================
// SERVO
// ============================================================================
void activarServoAmarillo() {
    Serial.println("servo amarillo activado");

    // Primer movimiento
    miServo.writeMicroseconds(reversePulse);
    delay(1000);

    // Pausa de 1 segundo
    miServo.writeMicroseconds(stopPulse);
    delay(1000);

    // Regresar
    miServo.writeMicroseconds(forwardPulse);
    delay(1000);

    // Detener al final
    miServo.writeMicroseconds(stopPulse);

    Serial.println(">>> SERVO FINALIZADO");
}

// ============================================================================
// START / STOP
// ============================================================================
void warmupCamara(int frames) {
    for (int i = 0; i < frames; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) {
            esp_camera_fb_return(fb);
        }
        delay(100);
        yield();
    }
}

void arrancarSistema() {
    if (sistemaActivo) {
        Serial.println(">>> El sistema ya estaba activo");
        return;
    }

    Serial.println(">>> START recibido");
    mostrarEstadoSuperior("INICIANDO...");
    digitalWrite(RELAY_PIN, HIGH);
    Serial.println(">>> RELE ENCENDIDO");

    if (!ei_camera_init()) {
        Serial.println("[ERROR] Fallo al inicializar cámara");
        digitalWrite(RELAY_PIN, LOW);
        mostrarEstadoSuperior("ERROR CAMARA");
        return;
    }

    aplicar_ajustes_camara();
    warmupCamara(3);

    sistemaActivo = true;
    ultimoTiempoInferencia = 0;
    ultimoTiempoDeteccionValida = 0;
    resetConteoObjeto();

    mostrarEstadoSuperior("SISTEMA ACTIVO");
    Serial.println(">>> SISTEMA ACTIVO");
}

void detenerSistema() {
    Serial.println(">>> STOP recibido");

    sistemaActivo = false;
    digitalWrite(RELAY_PIN, LOW);
    Serial.println(">>> RELE APAGADO");
    miServo.writeMicroseconds(stopPulse);

    if (is_initialised) {
        ei_camera_deinit();
        Serial.println(">>> CAMARA DETENIDA");
    }

    resetConteoObjeto();
    mostrarEstadoSuperior("SISTEMA DETENIDO");
}

// ============================================================================
// PROCESAR EVENTOS NEXTION
// ============================================================================
void procesarNextion() {
    while (NextionSerial.available() >= 7) {
        uint8_t inicio = NextionSerial.read();

        if (inicio == 0x65) {
            uint8_t page  = NextionSerial.read();
            uint8_t id    = NextionSerial.read();
            uint8_t event = NextionSerial.read();

            // 3 bytes finales FF FF FF
            NextionSerial.read();
            NextionSerial.read();
            NextionSerial.read();

            Serial.printf("Nextion -> page:%d id:%d event:%d\n", page, id, event);

            // Touch Release
            if (event == 0) {
                if (id == 2) {
                    arrancarSistema();   // b2 = Encender
                }
                else if (id == 1) {
                    detenerSistema();    // b1 = Apagar
                }
            }
        }
    }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    Serial.begin(115200);

    unsigned long inicio_espera = millis();
    while (!Serial && (millis() - inicio_espera < 5000)) {
        delay(10);
    }

    pinMode(RELAY_PIN, OUTPUT);
    digitalWrite(RELAY_PIN, LOW);

    miServo.setPeriodHertz(50);
    miServo.attach(SERVO_PIN, 500, 2400);
    miServo.writeMicroseconds(stopPulse);

    NextionSerial.begin(NEXTION_BAUD, SERIAL_8N1, NEXTION_RX, NEXTION_TX);
    delay(300);

    // Desactivar respuestas de confirmación
    NextionSerial.print("bkcmd=0");
    nextionEnd();
    delay(50);
    limpiarBufferNextion();

    nextionCmd("page 0");
    delay(200);

    limpiarPantallaNextion();

    Serial.println();
    Serial.println("== DETECTOR DE CAJAS + NEXTION + RELE + SERVO ==");
    Serial.println("ID 2 -> ENCENDER");
    Serial.println("ID 1 -> APAGAR");
    Serial.println("Servo en GPIO8 / D8");
    Serial.println("Esperando botón ENCENDER...");
    Serial.println();

    mostrar_config_actual();
    Serial.println("Envía 'h' para ver comandos disponibles.");
}

// ============================================================================
// LOOP
// ============================================================================
void loop() {
    procesar_comando_serial();
    procesarNextion();

    if (!sistemaActivo) {
        delay(5);
        yield();
        return;
    }

    if (DELAY_ENTRE_DETECCIONES <= 0 ||
        millis() - ultimoTiempoInferencia >= (unsigned long)DELAY_ENTRE_DETECCIONES) {
        ultimoTiempoInferencia = millis();
        ejecutarDeteccion();
    }

    delay(5);
    yield();
}

// ============================================================================
// DETECCIÓN E INFERENCIA
// ============================================================================
void ejecutarDeteccion(void) {
    if (ei_sleep(5) != EI_IMPULSE_OK) {
        return;
    }

    snapshot_buf = (uint8_t*)ps_malloc(
        EI_CAMERA_RAW_FRAME_BUFFER_COLS *
        EI_CAMERA_RAW_FRAME_BUFFER_ROWS *
        EI_CAMERA_FRAME_BYTE_SIZE
    );

    if (snapshot_buf == nullptr) {
        snapshot_buf = (uint8_t*)malloc(
            EI_CAMERA_RAW_FRAME_BUFFER_COLS *
            EI_CAMERA_RAW_FRAME_BUFFER_ROWS *
            EI_CAMERA_FRAME_BYTE_SIZE
        );

        if (snapshot_buf == nullptr) {
            Serial.println("[ERROR] Sin memoria para buffer de imagen");
            mostrarEstadoSuperior("ERROR MEMORIA");
            return;
        }
    }

    ei::signal_t signal;
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    signal.get_data = &ei_camera_get_data;

    if (!ei_camera_capture(
            (size_t)EI_CLASSIFIER_INPUT_WIDTH,
            (size_t)EI_CLASSIFIER_INPUT_HEIGHT,
            snapshot_buf)) {
        Serial.println("[ERROR] Fallo en captura de imagen");
        free(snapshot_buf);
        snapshot_buf = nullptr;
        mostrarEstadoSuperior("ERROR CAPTURA");
        return;
    }

    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);

    if (err != EI_IMPULSE_OK) {
        Serial.printf("[ERROR] Fallo en clasificador (código: %d)\n", err);
        free(snapshot_buf);
        snapshot_buf = nullptr;
        mostrarEstadoSuperior("ERROR MODELO");
        return;
    }

    bool hayDeteccionValida = false;
    String mejorColor = "";
    float mejorConfianza = 0.0f;

    #if EI_CLASSIFIER_OBJECT_DETECTION == 1
    {
        for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
            ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];

            if (bb.value < CONFIDENCE_THRESHOLD) {
                continue;
            }

            String colorNormalizado;
            if (!esColorContable(String(bb.label), colorNormalizado)) {
                continue;
            }

            hayDeteccionValida = true;

            Serial.printf("Color: %s - Confianza: %.0f%%\n",
                          bb.label,
                          bb.value * 100.0f);

            if (bb.value > mejorConfianza) {
                mejorConfianza = bb.value;
                mejorColor = colorNormalizado;
            }
        }
    }
    #endif

    if (hayDeteccionValida) {
        ultimoTiempoDeteccionValida = millis();

        mostrarEstadoSuperior("Viendo " + mejorColor + " " + String((int)(mejorConfianza * 100.0f)) + "%");

        if (!objetoYaContado) {
            if (mejorColor == colorCandidato) {
                conteoConfirmacion++;
            } else {
                colorCandidato = mejorColor;
                conteoConfirmacion = 1;
            }

            Serial.print("Candidato: ");
            Serial.print(colorCandidato);
            Serial.print(" | Confirmacion: ");
            Serial.print(conteoConfirmacion);
            Serial.print("/");
            Serial.println(FRAMES_CONFIRMACION);

            if (conteoConfirmacion >= FRAMES_CONFIRMACION) {
                registrarColor(mejorColor, mejorConfianza);
                objetoYaContado = true;
            }
        }
    }
    else {
        if (!objetoYaContado) {
            colorCandidato = "";
            conteoConfirmacion = 0;
            mostrarEstadoSuperior("SIN DETECCION");
        }

        if (objetoYaContado &&
            (millis() - ultimoTiempoDeteccionValida >= TIEMPO_SALIDA_OBJETO_MS)) {
            Serial.println("Objeto salio del area. Listo para el siguiente.");
            resetConteoObjeto();
            mostrarEstadoSuperior("LISTO PARA SIGUIENTE");
        }
    }

    free(snapshot_buf);
    snapshot_buf = nullptr;
}

// ============================================================================
// APLICAR AJUSTES DE CÁMARA
// ============================================================================
void aplicar_ajustes_camara(void) {
    sensor_t *s = esp_camera_sensor_get();
    if (s == NULL) {
        Serial.println("[ERROR] No se pudo acceder al sensor de cámara.");
        return;
    }

    s->set_brightness(s, CAMERA_BRIGHTNESS);
    s->set_saturation(s, CAMERA_SATURATION);

    if (CAMERA_EXPOSURE > 0) {
        s->set_exposure_ctrl(s, 0);
        s->set_aec_value(s, CAMERA_EXPOSURE);
    } else {
        s->set_exposure_ctrl(s, 1);
        s->set_aec2(s, 1);
    }

    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_wb_mode(s, 0);
    s->set_gain_ctrl(s, 1);
}

// ============================================================================
// MENÚ SERIAL
// ============================================================================
void procesar_comando_serial(void) {
    while (Serial.available()) {
        char c = Serial.read();

        if (c == '\n' || c == '\r') {
            if (serial_buf_pos == 0) continue;

            serial_buf[serial_buf_pos] = '\0';
            serial_buf_pos = 0;

            char cmd = serial_buf[0];

            if (cmd == 'h' || cmd == 'H' || strncmp(serial_buf, "help", 4) == 0) {
                mostrar_ayuda_serial();
            }
            else if (cmd == 'i' || cmd == 'I') {
                mostrar_config_actual();
            }
            else if (cmd == 'c' || cmd == 'C') {
                float val = atof(&serial_buf[1]);
                if (val >= 0.0 && val <= 1.0) {
                    CONFIDENCE_THRESHOLD = val;
                    Serial.printf(">> Confianza: %.0f%%\n", CONFIDENCE_THRESHOLD * 100.0f);
                } else {
                    Serial.println("[ERROR] Confianza debe estar entre 0.0 y 1.0");
                }
            }
            else if (cmd == 'b' || cmd == 'B') {
                int val = atoi(&serial_buf[1]);
                if (val >= -2 && val <= 2) {
                    CAMERA_BRIGHTNESS = val;
                    if (is_initialised) aplicar_ajustes_camara();
                    Serial.printf(">> Brillo: %d\n", CAMERA_BRIGHTNESS);
                } else {
                    Serial.println("[ERROR] Brillo debe estar entre -2 y 2");
                }
            }
            else if (cmd == 's' || cmd == 'S') {
                int val = atoi(&serial_buf[1]);
                if (val >= -2 && val <= 2) {
                    CAMERA_SATURATION = val;
                    if (is_initialised) aplicar_ajustes_camara();
                    Serial.printf(">> Saturación: %d\n", CAMERA_SATURATION);
                } else {
                    Serial.println("[ERROR] Saturación debe estar entre -2 y 2");
                }
            }
            else if (cmd == 'e' || cmd == 'E') {
                int val = atoi(&serial_buf[1]);
                if (val >= 0 && val <= 1200) {
                    CAMERA_EXPOSURE = val;
                    if (is_initialised) aplicar_ajustes_camara();

                    if (val == 0) {
                        Serial.println(">> Exposición: automática");
                    } else {
                        Serial.printf(">> Exposición: %d\n", CAMERA_EXPOSURE);
                    }
                } else {
                    Serial.println("[ERROR] Exposición debe estar entre 0 y 1200");
                }
            }
            else if (cmd == 'd' || cmd == 'D') {
                int val = atoi(&serial_buf[1]);
                if (val >= 0 && val <= 10000) {
                    DELAY_ENTRE_DETECCIONES = val;
                    if (val == 0) {
                        Serial.println(">> Delay: 0 ms");
                    } else {
                        Serial.printf(">> Delay: %d ms\n", DELAY_ENTRE_DETECCIONES);
                    }
                } else {
                    Serial.println("[ERROR] Delay debe estar entre 0 y 10000");
                }
            }
            else {
                Serial.println("Comando no reconocido. Envía 'h' para ayuda.");
            }
        }
        else if (serial_buf_pos < sizeof(serial_buf) - 1) {
            serial_buf[serial_buf_pos++] = c;
        }
    }
}

void mostrar_ayuda_serial(void) {
    Serial.println();
    Serial.println("=== COMANDOS DISPONIBLES ===");
    Serial.println("  c <0.0-1.0>   Umbral de confianza");
    Serial.println("  b <-2 a 2>    Brillo");
    Serial.println("  s <-2 a 2>    Saturacion");
    Serial.println("  e <0-1200>    Exposicion (0=auto)");
    Serial.println("  d <0-10000>   Delay entre detecciones");
    Serial.println("  i             Mostrar configuracion");
    Serial.println("  h             Mostrar ayuda");
    Serial.println("============================");
    Serial.println();
}

void mostrar_config_actual(void) {
    Serial.println();
    Serial.println("--- Configuracion actual ---");
    Serial.printf("Confianza: %.0f%%\n", CONFIDENCE_THRESHOLD * 100.0f);
    Serial.printf("Brillo: %d\n", CAMERA_BRIGHTNESS);
    Serial.printf("Saturacion: %d\n", CAMERA_SATURATION);

    if (CAMERA_EXPOSURE == 0) {
        Serial.println("Exposicion: automatico");
    } else {
        Serial.printf("Exposicion: %d\n", CAMERA_EXPOSURE);
    }

    if (DELAY_ENTRE_DETECCIONES == 0) {
        Serial.println("Delay: 0 ms");
    } else {
        Serial.printf("Delay: %d ms\n", DELAY_ENTRE_DETECCIONES);
    }

    Serial.println("----------------------------");
    Serial.println();
}

// ============================================================================
// CÁMARA
// ============================================================================
bool ei_camera_init(void) {
    if (is_initialised) return true;

    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        Serial.printf("[ERROR] esp_camera_init fallo (0x%x)\n", err);
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s == NULL) {
        Serial.println("[ERROR] No se pudo obtener referencia al sensor.");
        return false;
    }

    if (s->id.PID == OV3660_PID) {
        s->set_vflip(s, 1);
    }

    is_initialised = true;
    return true;
}

void ei_camera_deinit(void) {
    esp_err_t err = esp_camera_deinit();
    if (err != ESP_OK) {
        Serial.println("[ERROR] Fallo al desinicializar la camara");
        return;
    }

    is_initialised = false;
}

bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
    if (!is_initialised) {
        Serial.println("[ERROR] Camara no inicializada");
        return false;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("[ERROR] Fallo en esp_camera_fb_get()");
        return false;
    }

    bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, out_buf);
    esp_camera_fb_return(fb);

    if (!converted) {
        Serial.println("[ERROR] Conversion JPEG->RGB888 fallo");
        return false;
    }

    if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS) ||
        (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
        ei::image::processing::crop_and_interpolate_rgb888(
            out_buf,
            EI_CAMERA_RAW_FRAME_BUFFER_COLS,
            EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
            out_buf,
            img_width,
            img_height
        );
    }

    return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
    size_t pixel_ix = offset * 3;
    size_t pixels_left = length;
    size_t out_ptr_ix = 0;

    while (pixels_left != 0) {
        out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16)
                            + (snapshot_buf[pixel_ix + 1] << 8)
                            + snapshot_buf[pixel_ix];
        out_ptr_ix++;
        pixel_ix += 3;
        pixels_left--;
    }

    return 0;
}

// ============================================================================
// VERIFICACIÓN DE SENSOR
// ============================================================================
#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Este modelo requiere un sensor de camara. Verifica tu modelo Edge Impulse."
#endif