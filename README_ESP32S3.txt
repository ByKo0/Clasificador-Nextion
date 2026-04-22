README - Configuración de Entorno Arduino IDE (ESP32-S3)

Placa utilizada:
- XIAO ESP32S3

Configuración en Herramientas (Tools):

1. USB CDC On Boot:
   - Enabled

2. CPU Frequency:
   - 240MHz (WiFi)

3. Core Debug Level:
   - Error

4. USB DFU On Boot:
   - Disabled

5. Erase All Flash Before Sketch Upload:
   - Disabled

6. Events Run On:
   - Core 1

7. Flash Mode:
   - QIO 80MHz

8. Flash Size:
   - 8MB (64Mb)

9. JTAG Adapter:
   - Disabled

10. Arduino Runs On:
    - Core 0

11. USB Firmware MSC On Boot:
    - Disabled

12. Partition Scheme:
    - Default with SPIFFS (3MB APP / 1.5MB SPIFFS)

13. PSRAM:
    - OPI PSRAM

14. Upload Mode:
    - UART0 / Hardware CDC

15. Upload Speed:
    - 115200

16. USB Mode:
    - Hardware CDC and JTAG


Notas importantes:

- Asegúrate de seleccionar el puerto correcto (COM) antes de subir el código.
- La configuración de "USB CDC On Boot" en Enabled permite usar el puerto serial directamente.
- El uso de PSRAM (OPI PSRAM) es importante para aplicaciones con cámara o procesamiento pesado.
- El esquema de partición con SPIFFS permite almacenamiento interno para archivos.
- Core 0 se usa para Arduino, mientras Core 1 maneja eventos del sistema.


Recomendaciones:

- No cambiar la frecuencia de CPU a menos que sea necesario.
- Mantener el Flash Mode en QIO para mejor rendimiento.
- Si tienes problemas de carga, prueba cambiar el Upload Mode o el USB Mode.
